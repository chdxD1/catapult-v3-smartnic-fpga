// =====================================================================================================================
// gcm.v - ESP (RFC 4106, AES-256-GCM) engines of the fabric side
//
//   gcm_tx   encryption, between frame_edit Q and tx_mac Q (fabric transmit)
//   dlye     fixed-length delay line with enable, used by both engines
//   gcm_rx   decryption, between rx_mac Q and fwd Q (fabric receive)
//
// Position in the datapath (fabric side Q):
//   TX: ... fw_arb/fw_repl -> frame_edit -> [gcm_tx] -> tx_mac -> pcs_tx
//   RX: pcs_rx -> rx_mac -> [gcm_rx] -> fwd -> fw_fifo ...
//
// Stream convention ("fw" frame words): v/sop/eop/err, 256-bit words, lb = valid bytes in the last word (1..32),
// byte i of a word at bits [8i+7:8i] = the i-th byte on the wire. Both engines keep frame order and pass frames without
// ESP work through unchanged (same latency).
//
// Frame layout the engines work on (transport-mode ESP inside an L3VNI, offsets in bytes from the frame start):
//   0   outer Ethernet (14)      14  outer IPv4 (20)       34  UDP (8), dst port 4789      42  VXLAN (8)
//   50  inner Ethernet (14)      64  inner IPv4 (20) or IPv6 (40), protocol / next header 50 = ESP
//   84 (v4) / 104 (v6)  ESP header: SPI (4) + sequence number (4), then the 8-byte IV (= the 64-bit sequence number)
//   p = ESP header + 16        plaintext / ciphertext [p, p + lp), lp = payload + pad (0..3) + pad length byte + next header
//   then the 16-byte ICV (GCM tag)
//
// AES-GCM as used here (RFC 4106, 8-byte IV, 16-byte ICV, 64-bit extended sequence number as the IV):
//   J0           = salt (4 bytes, per SA) || IV (8 bytes) || 0x00000001   (counter blocks for the data use 2, 3, ...)
//   keystream_j  = AES_K(salt || IV || j + 2) for the j-th 16-byte block of the payload (two blocks per 256-bit word)
//   AAD          = SPI || sequence number (8 bytes, zero-padded to one block)
//   GHASH input  = AAD block, ciphertext blocks (last one zero-padded), length block {len(AAD) = 64 bits, len(C) in bits}
//   ICV          = GHASH(H; input) xor AES_K(J0), H = AES_K(0) and its powers H^2..H^8 precomputed on the host
//
// SA table (host table 15, 32 words of 128 bits per SA, written through the editor's table-write port on the TX clock
// and the fwd table-write port on the RX clock; bitw.v decodes the word index into rk_*/sa_* writes):
//   word 0..14   round keys of AES-256 (rk_st = stage 0..14)
//   word 16      editor: salt / SPI / sequence number (frame_edit, not used here)
//   word 17..20  H^1..H^4   -> sa_ws 1..4         (GCM bit order)
//   word 21      rx: {salt[127:96], spi[95:64], valid[63]} -> sa_ws 0 (gcm_rx only)
//   word 22..25  H^5..H^8   -> sa_ws 5..8
//
// GHASH scheme shared by both engines (see stage F): the 16-byte blocks to hash are queued in a block FIFO (up to four
// per cycle: AAD, lane 0, lane 1, length block) and multiplied in groups of up to eight blocks every four cycles with
// eight gfmul4 instances: block j of a group of m blocks is multiplied by H^(m-j), block 0 additionally carries the
// running hash Y; the eight products xored give the new Y (Horner's rule unrolled eight-fold). A group ends at the first
// block flagged last (the length block), so one group never spans two frames. The next group is issued in the cycle the
// previous products arrive, so the four-cycle latency of gfmul4 sets the pace: 8 blocks / 4 cycles = 2 blocks per cycle
// = one 256-bit word per cycle = line rate.
//
// FIFO visibility rule used throughout: an entry of an sdp_ram based FIFO is readable two cycles after its write (the
// read of the next head is issued one cycle ahead; a read in the write cycle would return undefined data), so the
// "readable" counters compare against a write pointer delayed by two cycles (xx_wd2).
// =====================================================================================================================

// ---------------------------------------------------------------------------------------------------------------------
// gcm_tx: ESP encryption engine on the fabric transmit side.
//
// The frame arrives with the ESP header and IV already inserted by the editor. A command on the sop word (ic_*) says
// where the plaintext starts (ic_p), the frame length (ic_len), the SA, its SPI and salt, the sequence number (= IV)
// and the next-header byte. The engine appends the ESP trailer (pad, pad length, next header), encrypts [p, end) with
// AES-CTR, computes the GCM tag over SPI||seq and the ciphertext and appends it (the frame grows by trailer + 16).
// Frames without the command pass through unchanged.
//
// Pipeline (one pipeline enable `en` moves A..R and the AES pipelines; GHASH works from the block FIFO and never stalls):
//   A   input register; the command is captured with the sop word
//   B   frame constants: pad, trailer, lengths, shift amount s = (16 - p mod 16) mod 16 (so 16-byte blocks sit on the
//       two 128-bit lanes of a word); pb_* hold the constants of the frame whose sop is in B, fc_* those of the frame
//       C is working on (the next frame's sop may sit in B while C still emits trailer words)
//   C   shifts the stream by s, inserts trailer and zero ICV placeholder bytes, generates extra words beyond the input
//       (c_fl) when the frame grew, issues the counter blocks to the two AES pipelines, builds the per-word control c_ctl
//   D1  delay line: the word waits D1 cycles for its keystream (AES latency 16)
//   E   xor with the keystream, byte-exact at the lanes' ends; emits the GHASH blocks into the block FIFO and E(J0)
//   F   GHASH (independent of en): groups of up to eight blocks, tags into the tag FIFO per frame in order
//   D2  delay line: the ciphertext waits D2 cycles for its tag
//   S/R R holds the word that carries the ICV until its tag exists (r_stall); S is a one-entry skid for the word in
//       flight when R stalls (the enable is a register and acts one cycle late)
//   R2  the tagged word, registered (tag mux and byte shifter in separate cycles)
//   H   shift back by s (output word w = shifted words w, w+1) and the store-and-forward output FIFO
//
// Output FIFO: tx_mac cannot pause inside a frame and the GHASH may stall the engine mid-frame, so a frame is offered
// to the MAC only when its last word is in the FIFO (tok = complete frames readable). A frame longer than the FIFO
// would deadlock, so frames are released early once the FIFO is nearly full (afull; jumbo frames then risk a gap).
//
// Counters: n_frames = frames out, n_esp = of which ESP, dbg = {stalls on the tag, block FIFO fill, output FIFO fill}.
// ---------------------------------------------------------------------------------------------------------------------
module gcm_tx #(parameter SAW = 8, D1 = 17, D2 = 16) (
    input  wire           clk,
    // ---- SA material (host, TX table-write clock) ----
    input  wire           rk_we,                    // round key write: stage rk_st (0..14) of SA rk_sa
    input  wire [SAW-1:0] rk_sa,
    input  wire [3:0]     rk_st,
    input  wire [127:0]   rk_d,
    input  wire           sa_we,                    // H powers: sa_ws 1..8 = H^1..H^8 (GCM bit order)
    input  wire [SAW-1:0] sa_wa,
    input  wire [3:0]     sa_ws,
    input  wire [127:0]   sa_wd,
    // ---- frame words from the editor ----
    input  wire           iv, isop, ieop, ierr,
    input  wire [5:0]     ilb,
    input  wire [255:0]   id,
    output wire           irdy,
    // ---- command from the editor, valid with the sop word ----
    input  wire           ic_esp,                   // this frame gets ESP treatment
    input  wire [SAW-1:0] ic_sa,                    // SA (round keys, H powers)
    input  wire [13:0]    ic_p, ic_len,             // plaintext start offset, frame length (bytes)
    input  wire [7:0]     ic_nh,                    // next-header byte for the trailer
    input  wire [63:0]    ic_seq,                   // 64-bit sequence number = IV
    input  wire [31:0]    ic_spi, ic_salt,          // SPI (AAD), salt (counter block prefix)
    // ---- frame words to tx_mac ----
    output wire           ov, osop, oeop, oerr,
    output wire [5:0]     olb,
    output wire [255:0]   od,
    input  wire           ordy,
    // ---- counters ----
    output wire [31:0]    n_frames, n_esp, dbg
);
    // byte reversal of a 128-bit block: wire order <-> GCM bit order (AES and GHASH operate on the GCM order)
    function [127:0] bswap;
        input [127:0] x;
        integer i;
        begin
            for (i = 0; i < 16; i = i + 1) bswap[8*i +: 8] = x[8*(15-i) +: 8];
        end
    endfunction
    integer fk;

    // ------------------------------------------------------------------
    // SA table: H^1..H^8 per SA, read (prefetched) for the frame GHASH works on
    // ------------------------------------------------------------------
    wire [127:0]   q_h [1:8];                       // q_h[k] = H^k of SA gh_sa
    reg  [SAW-1:0] gh_sa = 0;
    genvar sk;
    generate for (sk = 1; sk <= 8; sk = sk + 1) begin : gsa
        sdp_ram #(128, SAW) r_h (.clk(clk), .we(sa_we && sa_ws == sk), .waddr(sa_wa), .wdata(sa_wd), .raddr(gh_sa), .q(q_h[sk]));
    end endgenerate

    // ------------------------------------------------------------------
    // Flow control
    // ------------------------------------------------------------------
    reg          afull = 1'b0, gfull = 1'b0;        // registered FIFO levels (with slack for the words in flight)
    wire         c_flush;                           // C is generating words beyond the input (the frame grew)
    reg          en = 1'b1;                         // the word pipeline (A..R, AES) moves; a register, so its fanout is cheap
    wire         adv = en && !c_flush;              // the input side moves (C may be inserting words)
    assign irdy = adv;

    // ------------------------------------------------------------------
    // Stage A: input register; the command is captured with the sop word
    // ------------------------------------------------------------------
    reg           a_v = 0, a_sop = 0, a_eop = 0, a_err = 0, a_esp = 0;
    reg  [5:0]    a_lb = 0;
    reg  [255:0]  a_d = 0;
    reg [SAW-1:0] a_sa = 0;
    reg [13:0]    a_p = 0, a_len = 0;
    reg [7:0]     a_nh = 0;
    reg [63:0]    a_seq = 0;
    reg [31:0]    a_spi = 0, a_salt = 0;
    reg  [255:0]  dm;                               // input word with the bytes beyond lb zeroed (they must not reach the GHASH)
    integer bi;
    always @* begin
        dm = id;
        for (bi = 0; bi < 32; bi = bi + 1) if (ieop && bi >= ilb) dm[8*bi +: 8] = 8'd0;
    end
    always @(posedge clk) if (adv) begin
        a_v <= iv; a_sop <= isop; a_eop <= ieop; a_err <= ierr; a_lb <= ilb; a_d <= dm;
        if (iv && isop) begin
            a_esp <= ic_esp; a_sa <= ic_sa; a_p <= ic_p; a_len <= ic_len;
            a_nh <= ic_nh; a_seq <= ic_seq; a_spi <= ic_spi; a_salt <= ic_salt;
        end
    end

    // ------------------------------------------------------------------
    // Stage B: frame constants (registered at the sop, used by C from the sop word on)
    //   s       shift so that the plaintext starts on a 16-byte lane boundary: (16 - p mod 16) mod 16
    //   p1      shifted plaintext start (multiple of 16), p16 = p1 / 16 = index of the first ciphertext block
    //   lpay    plaintext length = len - p;  pad = (-(lpay + 2)) mod 4;  lp = lpay + pad + 2 (trailer included)
    //   nb      ciphertext blocks = ceil(lp / 16);  icv = p1 + lp = shifted offset of the ICV
    //   outlen  output frame length = p + lp + 16 (ESP) or len;  nsw = shifted words, now = output words
    // pb_*: constants of the frame whose sop is in B; fc_*: of the frame C is working on (taken over with its sop word)
    // ------------------------------------------------------------------
    reg          b_v = 0, b_sop = 0, b_eop = 0, b_err = 0;
    reg  [255:0] b_d = 0;
    reg           pb_esp = 0;
    reg [SAW-1:0] pb_sa = 0;
    reg [3:0]     pb_s = 0;
    reg [13:0]    pb_p1 = 0, pb_lpay = 0, pb_lp = 0, pb_icv = 0, pb_outlen = 0;
    reg [9:0]     pb_p16 = 0, pb_nb = 0, pb_nsw = 0, pb_now = 0;
    reg [1:0]     pb_pad = 0;
    reg [7:0]     pb_nh = 0;
    reg [63:0]    pb_seq = 0;
    reg [31:0]    pb_salt = 0, pb_spi = 0;
    reg           fc_esp = 0;
    reg [SAW-1:0] fc_sa = 0;
    reg [3:0]     fc_s = 0;
    reg [13:0]    fc_p1 = 0, fc_lpay = 0, fc_lp = 0, fc_icv = 0, fc_outlen = 0;
    reg [9:0]     fc_p16 = 0, fc_nb = 0, fc_nsw = 0, fc_now = 0;
    reg [1:0]     fc_pad = 0;
    reg [7:0]     fc_nh = 0;
    reg [63:0]    fc_seq = 0;
    reg [31:0]    fc_salt = 0, fc_spi = 0;
    wire         ld;                                // C takes over the sop word of a new frame (defined in C)
    // f_*: the constants C uses this cycle - the fresh pb_* in the sop cycle, the held fc_* afterwards
    wire           f_esp = ld ? pb_esp : fc_esp;
    wire [SAW-1:0] f_sa = ld ? pb_sa : fc_sa;
    wire [3:0]     f_s = ld ? pb_s : fc_s;
    wire [13:0]    f_p1 = ld ? pb_p1 : fc_p1, f_lpay = ld ? pb_lpay : fc_lpay, f_lp = ld ? pb_lp : fc_lp,
                   f_icv = ld ? pb_icv : fc_icv, f_outlen = ld ? pb_outlen : fc_outlen;
    wire [9:0]     f_p16 = ld ? pb_p16 : fc_p16, f_nb = ld ? pb_nb : fc_nb,
                   f_nsw = ld ? pb_nsw : fc_nsw, f_now = ld ? pb_now : fc_now;
    wire [1:0]     f_pad = ld ? pb_pad : fc_pad;
    wire [7:0]     f_nh = ld ? pb_nh : fc_nh;
    wire [63:0]    f_seq = ld ? pb_seq : fc_seq;
    wire [31:0]    f_salt = ld ? pb_salt : fc_salt, f_spi = ld ? pb_spi : fc_spi;
    always @(posedge clk) if (ld) begin
        fc_esp <= pb_esp; fc_sa <= pb_sa; fc_s <= pb_s; fc_p1 <= pb_p1; fc_lpay <= pb_lpay; fc_lp <= pb_lp;
        fc_icv <= pb_icv; fc_outlen <= pb_outlen; fc_p16 <= pb_p16; fc_nb <= pb_nb; fc_nsw <= pb_nsw; fc_now <= pb_now;
        fc_pad <= pb_pad; fc_nh <= pb_nh; fc_seq <= pb_seq; fc_salt <= pb_salt; fc_spi <= pb_spi;
    end
    // the constants, computed from the command captured in A
    wire [3:0]   s_c    = a_esp ? (4'd0 - a_p[3:0]) : 4'd0;        // (16 - p mod 16) mod 16
    wire [13:0]  p1_c   = a_p + {10'd0, s_c};
    wire [13:0]  lpay_c = a_len - a_p;
    wire [1:0]   pad_c  = 2'd0 - (lpay_c[1:0] + 2'd2);             // (-(lpay + 2)) mod 4
    wire [13:0]  lp_c   = lpay_c + {12'd0, pad_c} + 14'd2;
    wire [13:0]  icv_c  = p1_c + lp_c;
    wire [13:0]  outlen_c = a_esp ? a_p + lp_c + 14'd16 : a_len;
    wire [14:0]  shlen_c  = {1'b0, outlen_c} + {11'd0, s_c};
    always @(posedge clk) if (adv) begin
        b_v <= a_v; b_sop <= a_sop; b_eop <= a_eop; b_err <= a_err; b_d <= a_d;
        if (a_v && a_sop) begin
            pb_esp <= a_esp; pb_sa <= a_sa; pb_s <= s_c; pb_p1 <= p1_c; pb_p16 <= p1_c[13:4];
            pb_lpay <= lpay_c; pb_pad <= pad_c; pb_lp <= lp_c;
            pb_nb <= (lp_c + 14'd15) >> 4;                  // ciphertext blocks
            pb_icv <= icv_c; pb_outlen <= outlen_c;
            pb_nsw <= (shlen_c + 15'd31) >> 5;              // shifted words
            pb_now <= (outlen_c + 14'd31) >> 5;             // output words
            pb_nh <= a_nh; pb_seq <= a_seq; pb_salt <= a_salt; pb_spi <= a_spi;
        end
    end

    // ------------------------------------------------------------------
    // Stage C: shift by s, trailer, lane control, keystream issue
    // The shifted stream is built from the previous and the current input word (win >> (32 - s) bytes); shifted word
    // w covers shifted byte offsets [32w, 32w + 32). The two 128-bit lanes of a shifted word are ciphertext blocks
    // j0 = 2w - p16 and j1 = j0 + 1 when they lie in [0, nb).
    // ------------------------------------------------------------------
    reg  [255:0] c_prev = 0;                        // previous input word of the frame
    reg  [9:0]   c_w = 0;                           // shifted word index
    reg          c_fl = 0;                          // generating words beyond the input (eop seen)
    wire         c_take = adv && b_v;
    assign       ld     = c_take && b_sop;          // the sop word takes over the frame constants
    wire         c_go   = c_take || (en && c_fl);
    wire [9:0]   w      = c_w;
    wire [255:0] cur    = c_fl ? 256'd0 : b_d;
    wire [511:0] win    = {cur, c_prev};
    wire [255:0] sh     = win >> (8 * (6'd32 - {2'd0, f_s}));
    // trailer insertion: bytes [p1 + lpay, icv) are pad bytes 1, 2, .. (RFC 4303 default padding), the pad length and
    // the next header; bytes from icv on are zeroed (the tag is inserted at R)
    reg  [255:0] c_word;
    integer t;
    reg  [13:0]  x, tidx;
    always @* begin
        c_word = sh;
        for (t = 0; t < 32; t = t + 1) begin
            x = {w, 5'd0} + t;                      // shifted byte offset of byte t
            tidx = x - (f_p1 + f_lpay);             // index into the trailer
            if (f_esp && x >= f_p1 + f_lpay && x < f_icv)
                c_word[8*t +: 8] = (tidx < {12'd0, f_pad}) ? tidx[7:0] + 8'd1 : (tidx == {12'd0, f_pad}) ? {6'd0, f_pad} : f_nh;
            else if (f_esp && x >= f_icv)
                c_word[8*t +: 8] = 8'd0;
        end
    end
    // lane control for this shifted word
    wire signed [11:0] j0 = $signed({1'b0, w, 1'b0}) - $signed({2'b0, f_p16});   // block index of lane 0
    wire signed [11:0] j1 = j0 + 12'sd1;                                          // block index of lane 1
    wire signed [11:0] nbs = $signed({2'b0, f_nb});
    wire         rng0 = f_esp && j0 >= 0 && j0 < nbs;                             // lane 0 / 1 holds ciphertext
    wire         rng1 = f_esp && j1 >= 0 && j1 < nbs;
    wire [13:0]  rem0 = f_lp - {j0[9:0], 4'd0}, rem1 = f_lp - {j1[9:0], 4'd0};   // ciphertext bytes left from the lane on
    wire [4:0]   nby0 = (rem0 >= 14'd16) ? 5'd16 : rem0[4:0],                      // valid ciphertext bytes per lane
                 nby1 = (rem1 >= 14'd16) ? 5'd16 : rem1[4:0];
    wire         last_sw = (w == f_nsw - 10'd1);                                  // last shifted word of the frame
    wire         aad  = (rng0 && j0 == 0) || (rng1 && j1 == 0);                   // AAD block goes with ciphertext block 0
    wire         lenb = (rng0 && j0 == nbs - 12'sd1) || (rng1 && j1 == nbs - 12'sd1);   // length block after the last block
    wire         icv0 = f_esp && (w == f_icv[13:5]);                              // the ICV starts in this word ...
    wire         icv1 = f_esp && (w == f_icv[13:5] + 10'd1) && (f_icv[4:0] > 5'd16);   // ... and spills into the next one
    wire         o_valid = (w < f_now), o_last = (w == f_now - 10'd1);            // output word exists / is the frame's last
    wire [5:0]   o_lb = o_last ? (f_outlen[4:0] == 5'd0 ? 6'd32 : {1'b0, f_outlen[4:0]}) : 6'd32;
    // per-word control travelling with the word through D1, E, D2 to R (fields from the top: see the e_*/rg_* extracts)
    localparam CTW = 1+1+1+1+5+5+1+1+1+1+1+5+1+1+6+4+1+1+64+14+SAW+1;
    wire [CTW-1:0] c_ctl = {c_go, (w == 10'd0), rng1, rng0, nby1, nby0, aad, lenb, (w == 10'd0) && f_esp, icv0, icv1, f_icv[4:0],
                            o_valid, o_last, o_lb, f_s, f_esp, b_err && c_take, f_spi, f_seq[31:0], f_lp, f_sa, last_sw};
    always @(posedge clk) if (c_go) begin
        c_prev <= cur;
        if (last_sw) begin
            c_w <= 10'd0;
            c_fl <= 1'b0;
        end else begin
            c_w <= c_w + 10'd1;
            if (c_take && b_eop) c_fl <= 1'b1;
        end
    end
    assign c_flush = c_fl;
    // counter blocks: salt || IV || counter, counter 1 = J0 (for E(J0), issued with word 0), 2 + j for block j
    wire [127:0] ctr0 = bswap({f_salt, f_seq, (w == 10'd0) ? 32'd1 : 32'd2 + {20'd0, j0}});
    wire [127:0] ctr1 = bswap({f_salt, f_seq, 32'd2 + {20'd0, j1}});
    wire         ks0_v, ks1_v;
    wire [127:0] ks0, ks1;
    aes256_pipe #(SAW) aes0 (.clk(clk), .en(en), .rk_we(rk_we), .rk_sa(rk_sa), .rk_st(rk_st), .rk_d(rk_d),
                             .iv(c_go && f_esp && (w == 10'd0 || rng0)), .isa(f_sa), .ib(ctr0), .ov(ks0_v), .ob(ks0));
    aes256_pipe #(SAW) aes1 (.clk(clk), .en(en), .rk_we(rk_we), .rk_sa(rk_sa), .rk_st(rk_st), .rk_d(rk_d),
                             .iv(c_go && f_esp && rng1), .isa(f_sa), .ib(ctr1), .ov(ks1_v), .ob(ks1));

    // ------------------------------------------------------------------
    // Stage D1: the word waits for its keystream (AES latency 16 + the register in C)
    // ------------------------------------------------------------------
    wire [255:0]   e_in;
    wire [CTW-1:0] e_ctl;
    dlye #(256 + CTW, D1) d1 (.clk(clk), .en(en), .d({c_word, c_ctl}), .q({e_in, e_ctl}));

    // ------------------------------------------------------------------
    // Stage E: encrypt (xor keystream), GHASH blocks into the block FIFO, E(J0) into the frame-info ring
    // ------------------------------------------------------------------
    wire e_v = e_ctl[CTW-1] && en, e_sop = e_ctl[CTW-2], e_rng1 = e_ctl[CTW-3], e_rng0 = e_ctl[CTW-4];
    wire [4:0] e_nby1 = e_ctl[CTW-5 -: 5], e_nby0 = e_ctl[CTW-10 -: 5];
    wire e_aad = e_ctl[CTW-15], e_lenb = e_ctl[CTW-16], e_j0 = e_ctl[CTW-17];
    wire [63:0] e_spiseq = e_ctl[CTW-39 -: 64];
    wire [13:0] e_lp = e_ctl[SAW+1 +: 14];
    wire [SAW-1:0] e_sa = e_ctl[1 +: SAW];
    reg  [255:0] e_word;
    integer q;
    always @* begin
        e_word = e_in;
        for (q = 0; q < 16; q = q + 1) begin
            if (e_rng0 && q < e_nby0) e_word[8*q +: 8] = e_in[8*q +: 8] ^ ks0[8*q +: 8];
            if (e_rng1 && q < e_nby1) e_word[128 + 8*q +: 8] = e_in[128 + 8*q +: 8] ^ ks1[8*q +: 8];
        end
    end
    wire [127:0] blk_aad = {e_spiseq, 64'd0};                      // AAD = SPI || seq, zero-padded (GCM order)
    wire [127:0] blk_len = {64'd64, 47'd0, e_lp, 3'd0};            // length block: 64 bits of AAD, lp * 8 bits of ciphertext
    wire [127:0] blk0 = bswap(e_word[127:0]), blk1 = bswap(e_word[255:128]);   // the ciphertext lanes (bytes beyond nby are zero)
    // up to four blocks per cycle, in hashing order: AAD, lane 0, lane 1, length block; wl flags the last block of a frame
    wire [2:0]   nblk = {2'd0, e_v && e_aad} + {2'd0, e_v && e_rng0} + {2'd0, e_v && e_rng1} + {2'd0, e_v && e_lenb};
    reg  [127:0] wb [0:3];
    reg  [3:0]   wl;
    integer bk;
    always @* begin
        bk = 0; wb[0] = 0; wb[1] = 0; wb[2] = 0; wb[3] = 0; wl = 4'd0;
        if (e_v && e_aad)  begin wb[bk] = blk_aad; bk = bk + 1; end
        if (e_v && e_rng0) begin wb[bk] = blk0; bk = bk + 1; end
        if (e_v && e_rng1) begin wb[bk] = blk1; bk = bk + 1; end
        if (e_v && e_lenb) begin wb[bk] = blk_len; wl[bk] = 1'b1; bk = bk + 1; end
    end
    // frame-info ring (8 entries, frames in order): SA and E(J0) written at E, H^1..H^8 prefetched from the SA table
    reg  [127:0]   fi_ej0 [0:7];
    reg  [SAW-1:0] fi_sa [0:7];
    reg  [3:0]     fi_w = 0, fi_r = 0, pf_r = 0;    // write (E), read (GHASH done), prefetch pointers
    reg  [127:0]   fi_h [1:8][0:7];                 // fi_h[k][f] = H^k of pending frame f
    reg  [1:0]     pf_st = 0;                       // prefetch state
    integer fh;
    initial for (fk = 0; fk < 8; fk = fk + 1) begin
        fi_ej0[fk] = 0;
        fi_sa[fk] = 0;
        for (fh = 1; fh <= 8; fh = fh + 1) fi_h[fh][fk] = 0;
    end

    // ------------------------------------------------------------------
    // GHASH block FIFO: 128 entries of {last, block}, up to 4 writes and 8 reads per cycle.
    // 8 banks of 16 entries; the k-th block written in a cycle goes to bank (gw + k) mod 8, the j-th block read comes
    // from bank (gr + j) mod 8, so every bank has exactly one write and one read port (RAM, not registers).
    // ------------------------------------------------------------------
    reg  [7:0]   gw = 0, gr = 0, gw_d = 0, gw_d2 = 0;
    wire [7:0]   gcnt = gw_d2 - gr;                 // entries whose registered RAM data is current (written two cycles ago)
    always @(posedge clk) gfull <= ((gw - gr) > 8'd96);
    wire [128:0] gq [0:7];                          // read data for the entry gr + j
    wire [128:0] gqb [0:7];                         // read data per bank
    wire [128:0] gwd [0:7];
    wire         gwe [0:7];
    wire [3:0]   gwa [0:7], gra [0:7];
    genvar gk;
    generate for (gk = 0; gk < 8; gk = gk + 1) begin : gbank
        // write slot k lands in bank (gw + k) & 7 at address (gw + k) >> 3; bank b therefore takes slot k = (b - gw) & 7
        wire [2:0] slot = gk[2:0] - gw[2:0];
        assign gwe[gk] = (slot < nblk);             // at most 4 blocks per cycle: slots 0..3
        assign gwa[gk] = (gw + {5'd0, slot}) >> 3;
        assign gwd[gk] = {wl[slot[1:0]], wb[slot[1:0]]};
        wire [2:0] rslot = gk[2:0] - gr[2:0];       // bank b holds read entry j = (b - gr) & 7
        assign gra[gk] = (gr + {5'd0, rslot}) >> 3;
        sdp_ram #(129, 4) r (.clk(clk), .we(gwe[gk]), .waddr(gwa[gk]), .wdata(gwd[gk]), .raddr(gra[gk]), .q(gqb[gk]));
        wire [128:0] gqm = gqb[(gr[2:0] + gk[2:0]) & 3'd7];   // entry gr + j is in bank (gr + j) & 7
        reg  [128:0] gqr = 129'd0;                  // registered: the RAM output must not feed the multiplier directly
        always @(posedge clk) gqr <= gqm;
        assign gq[gk] = gqr;
    end endgenerate

    // ------------------------------------------------------------------
    // Stage F: GHASH, groups of up to 8 blocks every fourth cycle. The next group is issued in the result cycle, so the
    // multipliers' latency sets the pace: 8 blocks per 4 cycles = the two 128-bit lanes of a word per cycle = line rate.
    // Block j of a group of m blocks is multiplied by H^(m-j); block 0 also carries the running hash Y (xored in).
    // ------------------------------------------------------------------
    reg          g_phase = 0, g_last = 0;           // a group is in flight / it ends a frame
    reg  [127:0] Y = 0;                             // running hash of the frame being hashed
    wire [127:0] hv [0:8];                          // hv[k] = H^k of the frame being hashed
    assign hv[0] = 128'd0;
    genvar hk;
    generate for (hk = 1; hk <= 8; hk = hk + 1) begin : ghv
        assign hv[hk] = fi_h[hk][fi_r[2:0]];
    end endgenerate
    wire         g_busy = (fi_r != pf_r);           // a frame whose key powers are in place
    reg  [1:0]   gr_wait = 2'd0;                    // cycles until the registered RAM data for gr..gr+7 is current after an issue
    wire         gr_ok = (gr_wait == 2'd0);
    // group size: up to the first block flagged last among the entries whose data is current, else 8 once 8 are there
    wire [7:0]   lastv;                             // lastv[j]: entry gr + j is current and ends a frame
    genvar lk;
    generate for (lk = 0; lk < 8; lk = lk + 1) begin : glast
        assign lastv[lk] = (gcnt > lk) && gq[lk][128];
    end endgenerate
    wire [3:0] m_sel_c = lastv[0] ? 4'd1 : lastv[1] ? 4'd2 : lastv[2] ? 4'd3 : lastv[3] ? 4'd4 :
                         lastv[4] ? 4'd5 : lastv[5] ? 4'd6 : lastv[6] ? 4'd7 : lastv[7] ? 4'd8 : (gcnt >= 8'd8) ? 4'd8 : 4'd0;
    reg  [3:0] m_sel_r = 4'd0;                      // registered: the read pointer must not feed the multipliers' first stage
    always @(posedge clk) m_sel_r <= m_sel_c;
    wire [3:0] m_sel = gr_ok ? m_sel_r : 4'd0;      // gr_wait covers the one-cycle lag after an issue
    wire         mv [0:7];                          // product valid per multiplier
    wire [127:0] mp [0:7], mpm [0:7];               // mpm: the product when its multiplier delivers one, else 0
    wire         mv0 = mv[0];
    genvar pk;
    generate for (pk = 0; pk < 8; pk = pk + 1) begin : gpm
        assign mpm[pk] = mv[pk] ? mp[pk] : 128'd0;
    end endgenerate
    wire [127:0] Ynew = mpm[0] ^ mpm[1] ^ mpm[2] ^ mpm[3] ^ mpm[4] ^ mpm[5] ^ mpm[6] ^ mpm[7];
    // issue a group when none is in flight, or in the cycle the previous one's products arrive (unless it ended the frame)
    wire       issue = g_busy && (m_sel != 4'd0) && (!g_phase || (mv0 && !g_last));
    genvar mk;
    generate for (mk = 0; mk < 8; mk = mk + 1) begin : gmul
        wire [127:0] x = ((mk == 0) ? (mv0 ? Ynew : Y) : 128'd0) ^ gq[mk][127:0];   // block j, block 0 with the running hash
        wire [127:0] hp = (m_sel > mk) ? hv[m_sel - mk] : 128'd0;                      // H^(m-j)
        gfmul4 u (.clk(clk), .iv(issue && m_sel > mk), .a(x), .b(hp), .ov(mv[mk]), .p(mp[mk]));
    end endgenerate
    reg  [127:0] tg [0:7];                          // tag FIFO (per frame, in order)
    reg  [3:0]   tg_w = 0, tg_r = 0;
    initial for (fk = 0; fk < 8; fk = fk + 1) tg[fk] = 0;
    reg  [31:0]  c_fr = 0, c_esp = 0, c_stall = 0;
    always @(posedge clk) begin
        gw <= gw + {5'd0, nblk}; gw_d <= gw; gw_d2 <= gw_d;
        // after an issue: new address -> RAM q next cycle -> registered the cycle after; the products arrive after 4
        gr_wait <= issue ? 2'd3 : (gr_wait != 2'd0 ? gr_wait - 2'd1 : 2'd0);
        // E(J0) of a frame arrives from aes0 with the first keystream block (issued with word 0)
        if (e_v && e_j0) begin
            fi_ej0[fi_w[2:0]] <= bswap(ks0);
            fi_sa[fi_w[2:0]] <= e_sa;
            fi_w <= fi_w + 4'd1;
        end
        // prefetch the key powers of the next frame-info entry (3 cycles per frame, frames are longer)
        case (pf_st)
            2'd0: if (pf_r != fi_w) begin
                gh_sa <= fi_sa[pf_r[2:0]];
                pf_st <= 2'd1;
            end
            2'd1: pf_st <= 2'd2;                    // RAM address settled, q next cycle
            default: begin
                for (fh = 1; fh <= 8; fh = fh + 1) fi_h[fh][pf_r[2:0]] <= q_h[fh];
                pf_r <= pf_r + 4'd1;
                pf_st <= 2'd0;
            end
        endcase
        if (issue) begin
            gr <= gr + {4'd0, m_sel};
            g_last <= gq[m_sel - 4'd1][128];
        end
        g_phase <= issue ? 1'b1 : (mv0 ? 1'b0 : g_phase);
        if (mv0) begin
            Y <= g_last ? 128'd0 : Ynew;
            if (g_last) begin                       // frame complete: tag = GHASH xor E(J0)
                tg[tg_w[2:0]] <= Ynew ^ fi_ej0[fi_r[2:0]];
                tg_w <= tg_w + 4'd1;
                fi_r <= fi_r + 4'd1;
            end
        end
    end

    // ------------------------------------------------------------------
    // Stage D2: the ciphertext waits for the tag
    // ------------------------------------------------------------------
    wire [255:0]   g_in;
    wire [CTW-1:0] g_ctl;
    dlye #(256 + CTW, D2) d2 (.clk(clk), .en(en), .d({e_word, e_ctl}), .q({g_in, g_ctl}));

    // ------------------------------------------------------------------
    // Stages S / R: the pipeline enable is a register and acts one cycle late; R is where an ICV word waits for its
    // tag, and the one-entry skid S takes the word already in flight when R stalls.
    // ------------------------------------------------------------------
    wire         g_fresh = en && g_ctl[CTW-1];      // D2 shifted at the last edge and carries a word
    reg          s_v = 0;
    reg  [255:0] s_in = 0;
    reg  [CTW-1:0] s_ctl = 0;
    reg          rg_v = 0;
    reg  [255:0] rg_in = 0;
    reg  [CTW-1:0] rg_ctl = 0;
    wire rg_sop = rg_ctl[CTW-2], rg_icv0 = rg_ctl[CTW-18], rg_icv1 = rg_ctl[CTW-19];
    wire [4:0] rg_ofs = rg_ctl[CTW-20 -: 5];        // byte offset of the ICV in the word (icv0) / its continuation (icv1)
    wire rg_ovalid = rg_ctl[CTW-25], rg_olast = rg_ctl[CTW-26];
    wire [5:0] rg_olb = rg_ctl[CTW-27 -: 6];
    wire [3:0] rg_s = rg_ctl[CTW-33 -: 4];
    wire rg_esp = rg_ctl[CTW-37], rg_err = rg_ctl[CTW-38], rg_lastsw = rg_ctl[0];
    wire [127:0] tag = tg[tg_r[2:0]];
    wire         tag_ok = (tg_w != tg_r);
    wire         r_stall = rg_v && rg_icv0 && !tag_ok;   // the ICV word may not pass before its tag exists
    wire         h_emit  = rg_v && !r_stall;        // R moves on this cycle
    wire         r_free  = !rg_v || h_emit;
    wire         s_to_r  = r_free && s_v, g_to_r = r_free && !s_v && g_fresh, g_to_s = g_fresh && !g_to_r;
    wire         fi_full = ((fi_w - fi_r) >= 4'd6); // ESP frames whose GHASH is pending: the 8-entry frame rings must not wrap
    always @(posedge clk) begin                     // (GHASH drains without en, so this cannot deadlock)
        en <= !afull && !gfull && !r_stall && !s_v && !fi_full;
        if (r_free) rg_v <= s_v || g_fresh;
        if (s_to_r) begin
            rg_in <= s_in; rg_ctl <= s_ctl;
        end else if (g_to_r) begin
            rg_in <= g_in; rg_ctl <= g_ctl;
        end
        if (g_to_s) begin
            s_v <= 1'b1; s_in <= g_in; s_ctl <= g_ctl;
        end else if (s_to_r) s_v <= 1'b0;
        if (r_stall) c_stall <= c_stall + 32'd1;
        // the tag is consumed with its last word: the icv1 word if the ICV spills over, else the icv0 word
        if (h_emit && rg_icv1) tg_r <= tg_r + 4'd1;
        else if (h_emit && rg_icv0 && !(rg_ofs > 5'd16)) tg_r <= tg_r + 4'd1;
        if (h_emit && rg_sop) begin
            c_fr <= c_fr + 32'd1;
            if (rg_esp) c_esp <= c_esp + 32'd1;
        end
    end
    // R's word with the tag inserted (tag byte tb at shifted byte offset rg_ofs + tb; icv1 words take the part >= 32)
    reg  [255:0] rg_word;
    integer tb;
    reg  [5:0]   pos;
    always @* begin
        rg_word = rg_in;
        for (tb = 0; tb < 16; tb = tb + 1) begin
            pos = {1'b0, rg_ofs} + tb;
            if (rg_icv0 && pos < 32)  rg_word[8*pos[4:0] +: 8] = tag[127 - 8*tb -: 8];
            if (rg_icv1 && pos >= 32) rg_word[8*pos[4:0] +: 8] = tag[127 - 8*tb -: 8];
        end
    end

    // ------------------------------------------------------------------
    // Stage R2: the tagged word, registered (tag mux and byte shifter in separate cycles)
    // ------------------------------------------------------------------
    reg          r2_v = 0, r2_sop = 0, r2_ovalid = 0, r2_olast = 0, r2_lastsw = 0, r2_err = 0;
    reg  [5:0]   r2_olb = 0;
    reg  [3:0]   r2_s = 0;
    reg  [255:0] r2_word = 0;
    always @(posedge clk) begin
        r2_v <= h_emit;
        if (h_emit) begin
            r2_sop <= rg_sop; r2_ovalid <= rg_ovalid; r2_olast <= rg_olast; r2_lastsw <= rg_lastsw;
            r2_err <= rg_err; r2_olb <= rg_olb; r2_s <= rg_s; r2_word <= rg_word;
        end
    end

    // ------------------------------------------------------------------
    // Stage H: shift back by s (output word w = shifted words w, w+1), output FIFO
    // The previous shifted word is held; when its successor arrives the pair yields one output word. The last shifted
    // word of a frame may yield a word on its own (h_out2) when the output has one more word than the held pair.
    // ------------------------------------------------------------------
    reg          h_hv = 0, h_hsop = 0, h_holast = 0, h_herr = 0;
    reg  [5:0]   h_holb = 0;
    reg  [3:0]   h_hs = 0;
    reg  [255:0] h_hold = 0;
    wire [511:0] h_win  = {r2_word, h_hold};
    wire [255:0] h_out  = h_win >> (8 * h_hs);      // held word with the arriving one as successor
    wire [511:0] h_win2 = {256'd0, r2_word};
    wire [255:0] h_out2 = h_win2 >> (8 * r2_s);     // arriving last word (no successor)
    wire         emit_hold = r2_v && h_hv;
    wire         emit_new  = r2_v && r2_lastsw && r2_ovalid;
    // Output FIFO: 256 x 265 as two RAM banks by address parity (the two words written in one cycle differ in parity);
    // the entry behind the head is read in advance so a pop costs no cycle. Store-and-forward: a frame is offered to
    // the transmit MAC only when its last word is in (the MAC cannot pause inside a frame, and the GHASH may stall the
    // engine mid-frame); a frame longer than the FIFO would deadlock, so frames are released early once the FIFO is
    // nearly full (jumbo frames risk a gap).
    reg  [8:0]   of_w = 0, of_r = 0;
    wire [8:0]   of_cnt = of_w - of_r;
    always @(posedge clk) afull <= (of_cnt > 9'd192);   // registered, with room for the words in flight
    wire [264:0] w_hold = {h_herr, h_hsop, h_holast, h_holb, h_out}, w_new = {r2_err, r2_sop, r2_olast, r2_olb, h_out2};
    wire [8:0]   a_new = of_w + {8'd0, emit_hold};  // address of the second word written this cycle
    wire         we0 = (emit_hold && !of_w[0]) || (emit_new && !a_new[0]), we1 = (emit_hold && of_w[0]) || (emit_new && a_new[0]);
    wire [264:0] wd0 = (emit_hold && !of_w[0]) ? w_hold : w_new, wd1 = (emit_hold && of_w[0]) ? w_hold : w_new;
    wire [6:0]   wa0 = (emit_hold && !of_w[0]) ? of_w[7:1] : a_new[7:1], wa1 = (emit_hold && of_w[0]) ? of_w[7:1] : a_new[7:1];
    wire [8:0]   of_rn = of_r + 9'd1;               // the entry behind the head
    wire [264:0] oq0, oq1;
    sdp_ram #(265, 7) r_of0 (.clk(clk), .we(we0), .waddr(wa0), .wdata(wd0), .raddr(of_rn[0] ? of_r[7:1] : of_rn[7:1]), .q(oq0));
    sdp_ram #(265, 7) r_of1 (.clk(clk), .we(we1), .waddr(wa1), .wdata(wd1), .raddr(of_rn[0] ? of_rn[7:1] : of_r[7:1]), .q(oq1));
    // Visibility: the write pointer two cycles ago; entries below it are readable (a read of head+1 presented in the
    // cycle of its write would return undefined data). tok counts complete frames in the FIFO as eop words *readable*
    // (written two cycles ago, like of_cnt_rd) minus eop words popped; counting them at the write let a reader at the
    // frame's head run dry mid-frame when the last words had been written in the two cycles before.
    reg  [8:0]   of_wd = 0, of_wd2 = 0;
    wire [8:0]   of_cnt_rd = of_wd2 - of_r;
    reg  [8:0]   tok = 9'd0;                        // complete frames readable
    reg          tok_in_d = 1'b0, tok_in_d2 = 1'b0;
    reg          rd_inframe = 1'b0;                 // a frame is being read out
    wire         tok_in = (emit_hold && h_holast) || (emit_new && r2_olast);
    wire         tok_out = ov && ordy && oeop;
    always @(posedge clk) begin
        of_w <= of_w + {8'd0, emit_hold} + {8'd0, emit_new}; of_wd <= of_w; of_wd2 <= of_wd;
        tok_in_d <= tok_in; tok_in_d2 <= tok_in_d; tok <= tok + {8'd0, tok_in_d2} - {8'd0, tok_out};
        if (ov && ordy) rd_inframe <= !oeop;
        if (r2_v) begin
            h_hv <= r2_ovalid && !r2_lastsw; h_hold <= r2_word; h_hsop <= r2_sop; h_holast <= r2_olast;
            h_holb <= r2_olb; h_hs <= r2_s; h_herr <= r2_err;
        end
        if (ov && ordy) of_r <= of_r + 9'd1;
    end
    // whole frames only (early release when nearly full)
    assign ov = (of_cnt_rd != 9'd0) && (rd_inframe || tok != 9'd0 || afull);
    assign {oerr, osop, oeop, olb, od} = of_r[0] ? oq1 : oq0;
    assign n_frames = c_fr;
    assign n_esp = c_esp;
    assign dbg = {c_stall[15:0], gcnt, 1'b0, of_cnt};
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// dlye: delay line of N stages for a W-bit value, shifting only while en is high
// ---------------------------------------------------------------------------------------------------------------------
module dlye #(parameter W = 1, N = 1) (
    input  wire         clk,
    input  wire         en,
    input  wire [W-1:0] d,
    output wire [W-1:0] q
);
    reg [W-1:0] r [0:N-1];
    integer k;
    initial for (k = 0; k < N; k = k + 1) r[k] = {W{1'b0}};
    always @(posedge clk) if (en) begin
        r[0] <= d;
        for (k = 1; k < N; k = k + 1) r[k] <= r[k-1];
    end
    assign q = r[N-1];
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// gcm_rx: ESP decryption engine on the fabric receive side (between rx_mac and the forwarding engine).
//
// A VXLAN frame to UDP port 4789 whose inner IP header carries ESP (protocol / next header 50) with an SPI whose low
// SAW bits select an SA table entry with that SPI (and the valid bit) is decrypted in place: the first four words are
// parsed, the words then run one word behind the input (the frame length, hence the position of the last ciphertext
// block and of the 16-byte ICV, is only known when the next word or the end arrives), AES-CTR with the SA's keys,
// GHASH over SPI||seq and the ciphertext, ICV stripped (the frame shrinks by 16 bytes), tag compared when the last word
// leaves (a mismatch sets err: the transmitter will invert the FCS). Everything else passes through unchanged.
//
// Sideband with the eop word, for fwd and the editor's ESP removal: sb_esp (it was ESP), sb_ok (ICV matched),
// sb_nh / sb_pad (next header and pad length from the decrypted trailer) and sb_sa.
//
// Pipeline (`en` moves A..R and the AES pipelines; the GHASH works from its block FIFO):
//   IB  elastic input buffer: the receive MAC cannot be paused, so a frame that finds the buffer full is dropped whole
//       or, when it overflows midway, cut with a terminating eop word flagged err (n_ovf counts both). A frame is
//       released only once its first four words (or its end) are in, so the parse is complete when its sop is processed.
//   A   input register; the first four words are collected and parsed (launch), the SA entry read, the parse result
//       registered (l_*, pr_*) and taken over by C with the frame's sop word (fc_*)
//   D0  fixed delay so the parse (launched by word 3, + 2 cycles) is complete when the sop word reaches L
//   L   one-word lookback: a word is processed when its successor (or its own eop) is known, which fixes the length
//   C   shift by s, lane control, keystream issue, per-word control c_ctl (as in gcm_tx; the ICV, next-header and
//       pad-length byte positions are derived from the length)
//   D1  the word waits for its keystream
//   E   decrypt; GHASH blocks (from the *ciphertext*) into the block FIFO; E(J0); the received ICV and the trailer
//       bytes are collected per frame and pushed with the frame's last shifted word (fx_* ring)
//   F   GHASH as in gcm_tx
//   D2  the plaintext waits for the tag
//   S/R R holds the last shifted word of an ESP frame until the verdict (tag and received ICV present)
//   R2  registered word with its verdict and sideband
//   H   shift back, output FIFO (not store-and-forward: fwd never stalls)
//
// Per SA (sa_*): word 0 {salt[127:96], spi[95:64], valid[63]} (sa_ws 0), H^1..H^8 (sa_ws 1..8); round keys via rk_*.
// Counters: n_frames = frames out, n_esp = ESP frames, n_bad = ICV mismatches, n_ovf = input-buffer overflows.
// ---------------------------------------------------------------------------------------------------------------------
module gcm_rx #(parameter SAW = 8, D1 = 17, D2 = 16) (
    input  wire           clk,
    // ---- SA material (host, RX table-write clock) ----
    input  wire           rk_we,                    // round key write: stage rk_st (0..14) of SA rk_sa
    input  wire [SAW-1:0] rk_sa,
    input  wire [3:0]     rk_st,
    input  wire [127:0]   rk_d,
    input  wire           sa_we,                    // sa_ws 0 = {salt, spi, valid}, 1..8 = H^1..H^8
    input  wire [SAW-1:0] sa_wa,
    input  wire [3:0]     sa_ws,
    input  wire [127:0]   sa_wd,
    // ---- frame words from rx_mac ----
    input  wire           iv, isop, ieop, ierr,
    input  wire [5:0]     ilb,
    input  wire [255:0]   id,
    output wire           irdy,                     // always 1: the MAC cannot be stalled
    // ---- frame words to fwd ----
    output wire           ov, osop, oeop, oerr,
    output wire [5:0]     olb,
    output wire [255:0]   od,
    output wire           sb_esp, sb_ok,            // sideband, valid with the eop word: was ESP / ICV matched
    output wire [7:0]     sb_nh,                    // next header from the trailer
    output wire [1:0]     sb_pad,                   // pad length from the trailer
    output wire [SAW-1:0] sb_sa,                    // SA used
    input  wire           ordy,
    // ---- counters ----
    output wire [31:0]    n_frames, n_esp, n_bad, n_ovf, dbg
);
    // byte reversal of a 128-bit block: wire order <-> GCM bit order
    function [127:0] bswap;
        input [127:0] x;
        integer i;
        begin
            for (i = 0; i < 16; i = i + 1) bswap[8*i +: 8] = x[8*(15-i) +: 8];
        end
    endfunction
    integer fk;

    // ------------------------------------------------------------------
    // SA table: word 0 (salt / SPI / valid) read by the parser, H^1..H^8 prefetched for the GHASH
    // ------------------------------------------------------------------
    wire [127:0]   q_sa0;
    wire [127:0]   q_h [1:8];
    reg  [SAW-1:0] gh_sa = 0;
    wire [SAW-1:0] pa_sa;                           // SA of the frame being parsed (SPI low bits)
    sdp_ram #(128, SAW) r_sa0 (.clk(clk), .we(sa_we && sa_ws == 4'd0), .waddr(sa_wa), .wdata(sa_wd), .raddr(pa_sa), .q(q_sa0));
    genvar sk;
    generate for (sk = 1; sk <= 8; sk = sk + 1) begin : gsa
        sdp_ram #(128, SAW) r_h (.clk(clk), .we(sa_we && sa_ws == sk), .waddr(sa_wa), .wdata(sa_wd), .raddr(gh_sa), .q(q_h[sk]));
    end endgenerate

    // ------------------------------------------------------------------
    // Flow control
    // ------------------------------------------------------------------
    reg          afull = 1'b0, gfull = 1'b0;
    wire         c_flush;
    reg          en = 1'b1;
    wire         adv = en && !c_flush;
    assign irdy = 1'b1;                             // never stalls the receive MAC

    // ------------------------------------------------------------------
    // Elastic input buffer (IB): 64 x 265. The receive MAC cannot be paused; a word that finds the buffer full drops
    // the rest of its frame and a terminating eop word flagged err follows, so framing survives (counted in n_ovf).
    // ------------------------------------------------------------------
    reg  [6:0]   ib_w = 0, ib_r = 0, ib_wd = 0, ib_wd2 = 0;
    reg          ib_drop = 0;                       // dropping the rest of the current input frame
    reg  [31:0]  c_ovf = 0;
    // entries are readable two cycles after their write (the look-ahead read of ib_r+1 must not meet its write)
    wire [6:0]   ib_cnt = ib_w - ib_r, ib_cnt_rd = ib_wd2 - ib_r;
    wire         ib_full = (ib_cnt >= 7'd60);
    reg  [255:0] dm;                                // input word with the bytes beyond lb zeroed
    integer bi;
    always @* begin
        dm = id;
        for (bi = 0; bi < 32; bi = bi + 1) if (ieop && bi >= ilb) dm[8*bi +: 8] = 8'd0;
    end
    // a frame that finds the buffer full at its sop is dropped whole (nothing of it is written); one that overflows
    // midway is cut with a terminating eop word flagged err. Words outside a frame (no sop admitted) are never
    // written: an orphan eop word would be taken for a frame by the stages behind
    reg          ib_we;
    reg  [264:0] ib_wdat;
    reg          ib_inf = 0;                        // a sop was written, its eop not yet
    always @* begin
        ib_we = 1'b0;
        ib_wdat = {ierr, isop, ieop, ilb, dm};
        if (iv) begin
            if (ib_drop) begin
                if (ieop && ib_inf) begin ib_we = 1'b1; ib_wdat = {1'b1, 1'b0, 1'b1, 6'd32, 256'd0}; end
            end else if (ib_full) begin
                if (ieop && ib_inf && !isop) begin ib_we = 1'b1; ib_wdat = {1'b1, 1'b0, 1'b1, 6'd32, 256'd0}; end
            end else if (isop || ib_inf) ib_we = 1'b1;
        end
    end
    // a frame is released only once its first four words (or its end) are in, so those words leave back to back: the
    // parse (launched by word 3) must be complete when the sop word, which runs through the fixed-length delay line
    // D0, is processed
    reg  [6:0]   ib_ne = 0;                         // readable eop words (complete frames)
    reg          ib_we_eop_d = 0, ib_we_eop_d2 = 0;
    reg          ib_rdin = 0;                       // a frame is being released
    wire         q_v = (ib_cnt_rd != 7'd0) && (ib_rdin || ib_cnt_rd >= 7'd4 || ib_ne != 7'd0);
    wire         q_err, q_sop, q_eop;
    wire [5:0]   q_lb;
    wire [255:0] q_d;
    wire         ib_pop = adv && q_v;
    sdp_ram #(265, 6) r_ib (.clk(clk), .we(ib_we), .waddr(ib_w[5:0]), .wdata(ib_wdat),
                            .raddr(ib_pop ? ib_r[5:0] + 6'd1 : ib_r[5:0]), .q({q_err, q_sop, q_eop, q_lb, q_d}));
    always @(posedge clk) begin
        if (iv) begin
            if (ib_drop) begin
                if (ieop) ib_drop <= 1'b0;
            end else if (ib_full) begin
                c_ovf <= c_ovf + 32'd1;
                if (!ieop) ib_drop <= 1'b1;
            end
        end
        if (ib_we) begin                            // written word: in frame until an eop
            ib_w <= ib_w + 7'd1;
            ib_inf <= !ib_wdat[262];
        end else if (iv && isop && !ieop && (ib_full || ib_drop)) ib_inf <= 1'b0;   // a dropped frame leaves nothing behind
        ib_wd <= ib_w; ib_wd2 <= ib_wd;
        if (ib_pop) ib_r <= ib_r + 7'd1;
        ib_we_eop_d <= ib_we && ib_wdat[262]; ib_we_eop_d2 <= ib_we_eop_d;
        ib_ne <= ib_ne + {6'd0, ib_we_eop_d2} - {6'd0, ib_pop && q_eop};
        if (ib_pop) ib_rdin <= !q_eop;
    end

    // ------------------------------------------------------------------
    // Stage A: input register, parse of the first four words (128 bytes cover both IP versions up to the IV)
    // ------------------------------------------------------------------
    reg          a_v = 0, a_sop = 0, a_eop = 0, a_err = 0;
    reg  [5:0]   a_lb = 0;
    reg  [255:0] a_d = 0;
    reg  [255:0] w0 = 0, w1 = 0, w2 = 0;            // words 0..2 of the frame being collected
    reg  [1:0]   widx = 0;                          // index of the next word to collect
    reg          inframe = 0, launched = 0;
    // launch the parse with word 3, or earlier with the eop of a shorter frame (once per frame)
    wire         launch = a_v && !(launched && !a_sop) && ((inframe && widx == 2'd3) || (a_eop && (a_sop || widx != 2'd3)));
    // the frame's first 128 bytes as collected so far (word 3 or the eop word in a_d)
    wire [1023:0] Fx = a_sop ? {768'd0, a_d} :
                       (widx == 2'd1 ? {512'd0, a_d, w0} : (widx == 2'd2 ? {256'd0, a_d, w1, w0} : {a_d, w2, w1, w0}));
    always @(posedge clk) if (adv) begin
        a_v <= q_v; a_sop <= q_sop; a_eop <= q_eop; a_err <= q_err; a_lb <= q_lb; a_d <= q_d;
    end
    always @(posedge clk) if (adv && a_v) begin
        if (a_sop) begin
            w0 <= a_d; widx <= 2'd1; inframe <= !a_eop; launched <= launch;
        end else begin
            if (widx == 2'd1) w1 <= a_d;
            if (widx == 2'd2) w2 <= a_d;
            if (widx != 2'd3) widx <= widx + 2'd1;
            if (a_eop) inframe <= 1'b0;
            if (launch) launched <= 1'b1;
        end
    end
    // header fields (little-endian 16-bit reads: 0x0008 = ethertype 0x0800 IPv4, 0xDD86 = 0x86DD IPv6)
    // outer: ethertype IPv4 at byte 12, IP protocol 17 (UDP) at byte 23, UDP destination port 4789 (VXLAN) at byte 36
    wire        p_vx   = (Fx[8*12 +: 16] == 16'h0008) && (Fx[8*23 +: 8] == 8'd17) && ({Fx[8*36 +: 8], Fx[8*37 +: 8]} == 16'd4789);
    wire        p_v4   = (Fx[8*62 +: 16] == 16'h0008) && (Fx[8*64 +: 8] == 8'h45);        // inner IPv4 with a 20-byte header
    wire        p_v6   = (Fx[8*62 +: 16] == 16'hDD86) && (Fx[8*64 + 4 +: 4] == 4'd6);     // inner IPv6
    wire [7:0]  p_iplen = p_v6 ? 8'd40 : 8'd20;
    // inner IPv4 protocol (byte 64 + 9) or IPv6 next header (byte 64 + 6) = 50 (ESP)
    wire        p_esp  = p_vx && ((p_v4 && Fx[8*73 +: 8] == 8'd50) || (p_v6 && Fx[8*70 +: 8] == 8'd50));
    wire [7:0]  p_e    = 8'd64 + p_iplen;                                            // ESP header offset
    wire [31:0] p_spi  = {Fx[8*p_e +: 8], Fx[8*(p_e+1) +: 8], Fx[8*(p_e+2) +: 8], Fx[8*(p_e+3) +: 8]};
    wire [31:0] p_seq  = {Fx[8*(p_e+4) +: 8], Fx[8*(p_e+5) +: 8], Fx[8*(p_e+6) +: 8], Fx[8*(p_e+7) +: 8]};
    wire [63:0] p_iv   = {Fx[8*(p_e+8) +: 8], Fx[8*(p_e+9) +: 8], Fx[8*(p_e+10) +: 8], Fx[8*(p_e+11) +: 8],
                          Fx[8*(p_e+12) +: 8], Fx[8*(p_e+13) +: 8], Fx[8*(p_e+14) +: 8], Fx[8*(p_e+15) +: 8]};
    // parse result registered at launch, SA entry read in the following cycle, frame constants complete two cycles after launch
    reg         l_v = 0, l_esp = 0;
    reg [31:0]  l_spi = 0, l_seq = 0;
    reg [63:0]  l_iv = 0;
    reg [7:0]   l_p = 0;                            // ciphertext start = ESP header + 16
    assign pa_sa = l_spi[SAW-1:0];
    always @(posedge clk) if (adv) begin
        l_v <= launch;
        if (launch) begin
            l_esp <= p_esp; l_spi <= p_spi; l_seq <= p_seq; l_iv <= p_iv; l_p <= p_e + 8'd16;
        end
    end
    reg           pr_esp = 0;
    reg [SAW-1:0] pr_sa = 0;
    reg [3:0]     pr_s = 0;
    reg [7:0]     pr_p = 0, pr_p1 = 0;
    reg [3:0]     pr_p16 = 0;
    reg [63:0]    pr_iv = 0;
    reg [31:0]    pr_spi = 0, pr_seq = 0, pr_salt = 0;
    reg           m_v = 0;                          // one more cycle: the SA entry is in q_sa0 now
    always @(posedge clk) if (adv) begin
        m_v <= l_v;
        if (m_v) begin
            // ESP only if the SA entry is valid and holds this SPI; s, p1, p16 as in gcm_tx
            pr_esp <= l_esp && q_sa0[63] && (q_sa0[95:64] == l_spi); pr_sa <= l_spi[SAW-1:0]; pr_salt <= q_sa0[127:96];
            pr_s <= l_esp ? (4'd0 - l_p[3:0]) : 4'd0;
            pr_p <= l_p;
            pr_p1 <= l_p + {4'd0, (4'd0 - l_p[3:0])};
            pr_p16 <= (l_p + {4'd0, (4'd0 - l_p[3:0])}) >> 4;
            pr_iv <= l_iv; pr_spi <= l_spi; pr_seq <= l_seq;
        end
    end
    // the frame constants used by C are taken over when its sop word is processed (the parse may already hold the next frame)
    reg           fc_esp = 0;
    reg [SAW-1:0] fc_sa = 0;
    reg [3:0]     fc_s = 0;
    reg [7:0]     fc_p = 0, fc_p1 = 0;
    reg [3:0]     fc_p16 = 0;
    reg [63:0]    fc_iv = 0;
    reg [31:0]    fc_spi = 0, fc_seq = 0, fc_salt = 0;
    wire        ld;
    wire           f_esp = ld ? pr_esp : fc_esp;
    wire [SAW-1:0] f_sa = ld ? pr_sa : fc_sa;
    wire [3:0]     f_s = ld ? pr_s : fc_s;
    wire [7:0]     f_p = ld ? pr_p : fc_p, f_p1 = ld ? pr_p1 : fc_p1;
    wire [3:0]     f_p16 = ld ? pr_p16 : fc_p16;
    wire [63:0]    f_iv = ld ? pr_iv : fc_iv;
    wire [31:0]    f_spi = ld ? pr_spi : fc_spi, f_seq = ld ? pr_seq : fc_seq, f_salt = ld ? pr_salt : fc_salt;
    always @(posedge clk) if (ld) begin
        fc_esp <= pr_esp; fc_sa <= pr_sa; fc_s <= pr_s; fc_p <= pr_p; fc_p1 <= pr_p1; fc_p16 <= pr_p16;
        fc_iv <= pr_iv; fc_spi <= pr_spi; fc_seq <= pr_seq; fc_salt <= pr_salt;
    end

    // ------------------------------------------------------------------
    // Stage D0: the words wait for the parse (launch at word 3, +2 cycles)
    // ------------------------------------------------------------------
    wire         b_v, b_sop, b_eop, b_err;
    wire [5:0]   b_lb;
    wire [255:0] b_d;
    dlye #(1+1+1+1+6+256, 6) d0 (.clk(clk), .en(adv), .d({a_v, a_sop, a_eop, a_err, a_lb, a_d}),
                                 .q({b_v, b_sop, b_eop, b_err, b_lb, b_d}));

    // ------------------------------------------------------------------
    // Stage L: one-word lookback (the held word is processed when its successor, or its own eop, is known)
    // ------------------------------------------------------------------
    reg          h_v = 0, h_sop = 0, h_eop = 0, h_err = 0;
    reg  [5:0]   h_lb = 0;
    reg  [255:0] h_d = 0;
    reg  [9:0]   h_k = 0;                           // index of the held word within its frame
    wire         nxt_here = adv && b_v;             // the successor arrives now
    wire         proc = h_v && (h_eop || nxt_here) && en && !c_flush;   // process the held word
    assign       ld = proc && h_sop;
    wire         len_known = h_eop || (nxt_here && b_eop);
    wire [13:0]  len = h_eop ? {h_k, 5'd0} + {8'd0, h_lb} : {h_k + 10'd1, 5'd0} + {8'd0, b_lb};   // frame length in bytes
    always @(posedge clk) begin
        if (nxt_here && en) begin
            h_v <= 1'b1; h_sop <= b_sop; h_eop <= b_eop; h_err <= b_err; h_lb <= b_lb; h_d <= b_d;
            h_k <= b_sop ? 10'd0 : h_k + 10'd1;
        end else if (proc && h_eop) h_v <= 1'b0;
    end

    // ------------------------------------------------------------------
    // Stage C: shift by s, lane control, keystream issue (see gcm_tx; here the positions derived from the length are
    // only valid once the length is known, i.e. from the word before the last one on)
    // ------------------------------------------------------------------
    reg  [255:0] c_prev = 0;
    reg  [9:0]   c_w = 0;
    reg          c_fl = 0;
    reg  [13:0]  c_len = 0;                         // length kept while generating words beyond the input
    wire         c_go  = proc || (en && c_fl);
    wire [9:0]   w     = c_w;
    wire [13:0]  lenc  = c_fl ? c_len : len;        // frame length (valid when known)
    wire         known = c_fl || len_known;
    wire [255:0] cur   = c_fl ? 256'd0 : h_d;
    wire [511:0] win   = {cur, c_prev};
    wire [255:0] sh    = win >> (8 * (6'd32 - {2'd0, f_s}));
    wire [14:0]  shlen = {1'b0, lenc} + {11'd0, f_s};
    wire [9:0]   nsw   = (shlen + 15'd31) >> 5;    // shifted words of the frame
    wire         last_sw = known && (w == nsw - 10'd1);
    wire [13:0]  ct_end = lenc - 14'd16;            // original offset where the ICV starts
    wire [13:0]  out_len = f_esp ? lenc - 14'd16 : lenc;   // the ICV is stripped
    wire [9:0]   now = (out_len + 14'd31) >> 5;    // output words
    wire signed [11:0] j0 = $signed({1'b0, w, 1'b0}) - $signed({8'd0, f_p16});
    wire signed [11:0] j1 = j0 + 12'sd1;
    wire [13:0]  st0 = {w, 5'd0} - {10'd0, f_s}, st1 = st0 + 14'd16;   // original offsets of the two lanes
    wire         rng0 = f_esp && j0 >= 0 && (!known || st0 < ct_end);
    wire         rng1 = f_esp && j1 >= 0 && (!known || st1 < ct_end);
    wire [4:0]   nby0 = (!known || ct_end - st0 >= 14'd16) ? 5'd16 : ct_end[4:0] - st0[4:0];
    wire [4:0]   nby1 = (!known || ct_end - st1 >= 14'd16) ? 5'd16 : ct_end[4:0] - st1[4:0];
    wire         aad  = (rng0 && j0 == 0) || (rng1 && j1 == 0);
    wire         lenb = known && ((rng0 && ct_end - st0 <= 14'd16) || (rng1 && ct_end - st1 <= 14'd16));
    wire [13:0]  icv_sh = ct_end + {10'd0, f_s};    // shifted offset of the ICV
    wire         icv0 = f_esp && known && (w == icv_sh[13:5]);
    wire         icv1 = f_esp && known && (w == icv_sh[13:5] + 10'd1) && (icv_sh[4:0] > 5'd16);
    wire [13:0]  nh_sh = icv_sh - 14'd1, pad_sh = icv_sh - 14'd2;   // trailer: next header / pad length precede the ICV
    wire         nh_here = f_esp && known && (w == nh_sh[13:5]), pad_here = f_esp && known && (w == pad_sh[13:5]);
    wire         o_valid = !known || (w < now), o_last = known && (w == now - 10'd1);
    wire [5:0]   o_lb = o_last ? (out_len[4:0] == 5'd0 ? 6'd32 : {1'b0, out_len[4:0]}) : 6'd32;
    wire [13:0]  lc = lenc - {6'd0, f_p} - 14'd16;  // ciphertext length (for the length block)
    localparam CTW = 1+1+1+1+5+5+1+1+1+1+1+5+1+5+1+5+1+1+6+4+1+1+64+14+SAW+1;
    wire [CTW-1:0] c_ctl = {c_go, (w == 10'd0), rng1, rng0, nby1, nby0, aad, lenb, (w == 10'd0) && f_esp, icv0, icv1, icv_sh[4:0],
                            nh_here, nh_sh[4:0], pad_here, pad_sh[4:0],
                            o_valid, o_last, o_lb, f_s, f_esp, h_err && proc, f_spi, f_seq, lc, f_sa, last_sw};
    always @(posedge clk) if (c_go) begin
        c_prev <= cur;
        if (last_sw) begin
            c_w <= 10'd0;
            c_fl <= 1'b0;
        end else begin
            c_w <= c_w + 10'd1;
            if (proc && h_eop) begin
                c_fl <= 1'b1;
                c_len <= len;
            end
        end
    end
    assign c_flush = c_fl;
    // counter blocks: salt || IV || counter (1 = J0 with word 0, 2 + j for block j)
    wire [127:0] ctr0 = bswap({f_salt, f_iv, (w == 10'd0) ? 32'd1 : 32'd2 + {20'd0, j0}});
    wire [127:0] ctr1 = bswap({f_salt, f_iv, 32'd2 + {20'd0, j1}});
    wire         ks0_v, ks1_v;
    wire [127:0] ks0, ks1;
    aes256_pipe #(SAW) aes0 (.clk(clk), .en(en), .rk_we(rk_we), .rk_sa(rk_sa), .rk_st(rk_st), .rk_d(rk_d),
                             .iv(c_go && f_esp && (w == 10'd0 || rng0)), .isa(f_sa), .ib(ctr0), .ov(ks0_v), .ob(ks0));
    aes256_pipe #(SAW) aes1 (.clk(clk), .en(en), .rk_we(rk_we), .rk_sa(rk_sa), .rk_st(rk_st), .rk_d(rk_d),
                             .iv(c_go && f_esp && rng1), .isa(f_sa), .ib(ctr1), .ov(ks1_v), .ob(ks1));

    // ------------------------------------------------------------------
    // Stages D1 / E: decrypt, GHASH over the ciphertext, ICV and trailer bytes
    // ------------------------------------------------------------------
    wire [255:0]   e_in;
    wire [CTW-1:0] e_ctl;
    dlye #(256 + CTW, D1) d1 (.clk(clk), .en(en), .d({sh, c_ctl}), .q({e_in, e_ctl}));
    wire e_v = e_ctl[CTW-1] && en, e_rng1 = e_ctl[CTW-3], e_rng0 = e_ctl[CTW-4];
    wire [4:0] e_nby1 = e_ctl[CTW-5 -: 5], e_nby0 = e_ctl[CTW-10 -: 5];
    wire e_aad = e_ctl[CTW-15], e_lenb = e_ctl[CTW-16], e_j0 = e_ctl[CTW-17], e_icv0 = e_ctl[CTW-18], e_icv1 = e_ctl[CTW-19];
    wire [4:0] e_iofs = e_ctl[CTW-20 -: 5];        // byte offset of the ICV in the word
    wire e_nhh = e_ctl[CTW-25];                     // the next-header byte is in this word, at e_nhofs
    wire [4:0] e_nhofs = e_ctl[CTW-26 -: 5];
    wire e_padh = e_ctl[CTW-31];                    // the pad-length byte is in this word, at e_padofs
    wire [4:0] e_padofs = e_ctl[CTW-32 -: 5];
    wire [63:0] e_spiseq = e_ctl[CTW-51 -: 64];
    wire [13:0] e_lc = e_ctl[SAW+1 +: 14];
    wire [SAW-1:0] e_sa = e_ctl[1 +: SAW];
    wire e_lastsw = e_ctl[0];
    reg  [255:0] e_word;                            // decrypted word
    integer q;
    always @* begin
        e_word = e_in;
        for (q = 0; q < 16; q = q + 1) begin
            if (e_rng0 && q < e_nby0) e_word[8*q +: 8] = e_in[8*q +: 8] ^ ks0[8*q +: 8];
            if (e_rng1 && q < e_nby1) e_word[128 + 8*q +: 8] = e_in[128 + 8*q +: 8] ^ ks1[8*q +: 8];
        end
    end
    // ciphertext blocks for GHASH come from the input word with the bytes beyond the ciphertext zeroed
    reg  [127:0] cb0, cb1;
    integer cq;
    always @* begin
        cb0 = 128'd0; cb1 = 128'd0;
        for (cq = 0; cq < 16; cq = cq + 1) begin
            if (cq < e_nby0) cb0[8*cq +: 8] = e_in[8*cq +: 8];
            if (cq < e_nby1) cb1[8*cq +: 8] = e_in[128 + 8*cq +: 8];
        end
    end
    wire [127:0] blk_aad = {e_spiseq, 64'd0};                      // AAD = SPI || seq
    wire [127:0] blk_len = {64'd64, 47'd0, e_lc, 3'd0};            // length block: 64 bits of AAD, lc * 8 bits of ciphertext
    wire [2:0]   nblk = {2'd0, e_v && e_aad} + {2'd0, e_v && e_rng0} + {2'd0, e_v && e_rng1} + {2'd0, e_v && e_lenb};
    reg  [127:0] wb [0:3];
    reg  [3:0]   wl;
    integer bk;
    always @* begin
        bk = 0; wb[0] = 0; wb[1] = 0; wb[2] = 0; wb[3] = 0; wl = 4'd0;
        if (e_v && e_aad)  begin wb[bk] = blk_aad; bk = bk + 1; end
        if (e_v && e_rng0) begin wb[bk] = bswap(cb0); bk = bk + 1; end
        if (e_v && e_rng1) begin wb[bk] = bswap(cb1); bk = bk + 1; end
        if (e_v && e_lenb) begin wb[bk] = blk_len; wl[bk] = 1'b1; bk = bk + 1; end
    end
    // per-frame collection of the received ICV and the trailer bytes, pushed with the frame's last shifted word
    // into the fx_* ring (8 entries, frames in order), where R picks them up for the verdict and the sideband
    reg  [127:0] fr_icv = 0;                        // accumulated so far for the current frame
    reg  [7:0]   fr_nh = 0;
    reg  [1:0]   fr_pad = 0;
    reg  [127:0] fx_icv [0:7];
    reg  [7:0]   fx_nh [0:7];
    reg  [1:0]   fx_pad [0:7];
    reg          fx_esp [0:7];
    reg  [3:0]   fx_w = 0, fx_r = 0;
    initial for (fk = 0; fk < 8; fk = fk + 1) begin
        fx_icv[fk] = 0;
        fx_nh[fk] = 0;
        fx_pad[fk] = 0;
        fx_esp[fk] = 0;
    end
    reg  [127:0] icv_acc;                           // fr_icv with the ICV bytes of this word merged in (GCM order)
    integer tb;
    reg  [5:0]   pos;
    always @* begin
        icv_acc = fr_icv;
        for (tb = 0; tb < 16; tb = tb + 1) begin
            pos = {1'b0, e_iofs} + tb;
            if (e_icv0 && pos < 32)  icv_acc[127 - 8*tb -: 8] = e_in[8*pos[4:0] +: 8];
            if (e_icv1 && pos >= 32) icv_acc[127 - 8*tb -: 8] = e_in[8*pos[4:0] +: 8];
        end
    end
    // frame-info ring for the GHASH: SA and E(J0) written at E, H^1..H^8 prefetched (as in gcm_tx)
    reg  [127:0]   fi_ej0 [0:7];
    reg  [SAW-1:0] fi_sa [0:7];
    reg  [3:0]     fi_w = 0, fi_r = 0, pf_r = 0;
    reg  [127:0]   fi_h [1:8][0:7];                 // fi_h[k][f] = H^k of pending frame f
    reg  [1:0]     pf_st = 0;
    integer fh;
    initial for (fk = 0; fk < 8; fk = fk + 1) begin
        fi_ej0[fk] = 0;
        fi_sa[fk] = 0;
        for (fh = 1; fh <= 8; fh = fh + 1) fi_h[fh][fk] = 0;
    end

    // ------------------------------------------------------------------
    // GHASH block FIFO: 8 banks of 16 x {last, block}; the k-th block written in a cycle goes to bank (gw + k) mod 8,
    // the j-th block read comes from bank (gr + j) mod 8, so every bank has one write and one read port (as in gcm_tx)
    // ------------------------------------------------------------------
    reg  [7:0]   gw = 0, gr = 0, gw_d = 0, gw_d2 = 0;
    wire [7:0]   gcnt = gw_d2 - gr;                 // entries whose registered RAM data is current (written two cycles ago)
    always @(posedge clk) gfull <= ((gw - gr) > 8'd96);
    wire [128:0] gq [0:7];                          // bank read data for the entry gr + j
    wire [128:0] gqb [0:7];                         // per bank
    wire [128:0] gwd [0:7];
    wire         gwe [0:7];
    wire [3:0]   gwa [0:7], gra [0:7];
    genvar gk;
    generate for (gk = 0; gk < 8; gk = gk + 1) begin : gbank
        // write slot k lands in bank (gw + k) & 7 at address (gw + k) >> 3; bank b therefore takes slot k = (b - gw) & 7
        wire [2:0] slot = gk[2:0] - gw[2:0];
        assign gwe[gk] = (slot < nblk);             // at most 4 blocks per cycle: slots 0..3
        assign gwa[gk] = (gw + {5'd0, slot}) >> 3;
        assign gwd[gk] = {wl[slot[1:0]], wb[slot[1:0]]};
        wire [2:0] rslot = gk[2:0] - gr[2:0];       // bank b holds read entry j = (b - gr) & 7
        assign gra[gk] = (gr + {5'd0, rslot}) >> 3;
        sdp_ram #(129, 4) r (.clk(clk), .we(gwe[gk]), .waddr(gwa[gk]), .wdata(gwd[gk]), .raddr(gra[gk]), .q(gqb[gk]));
        wire [128:0] gqm = gqb[(gr[2:0] + gk[2:0]) & 3'd7];   // entry gr + j is in bank (gr + j) & 7
        reg  [128:0] gqr = 129'd0;                  // registered: the RAM output must not feed the multiplier directly
        always @(posedge clk) gqr <= gqm;
        assign gq[gk] = gqr;
    end endgenerate

    // ------------------------------------------------------------------
    // Stage F: GHASH, groups of up to 8 blocks every fourth cycle (identical to gcm_tx)
    // ------------------------------------------------------------------
    reg          g_phase = 0, g_last = 0;
    reg  [127:0] Y = 0;
    wire [127:0] hv [0:8];                          // hv[k] = H^k of the frame being hashed
    assign hv[0] = 128'd0;
    genvar hk;
    generate for (hk = 1; hk <= 8; hk = hk + 1) begin : ghv
        assign hv[hk] = fi_h[hk][fi_r[2:0]];
    end endgenerate
    wire         g_busy = (fi_r != pf_r);           // a frame whose key powers are in place
    reg  [1:0]   gr_wait = 2'd0;                    // cycles until the registered RAM data for gr..gr+7 is current after an issue
    wire         gr_ok = (gr_wait == 2'd0);
    // group size: up to the first block flagged last among the entries whose data is current, else 8 once 8 are there
    wire [7:0]   lastv;                             // lastv[j]: entry gr + j is current and ends a frame
    genvar lk;
    generate for (lk = 0; lk < 8; lk = lk + 1) begin : glast
        assign lastv[lk] = (gcnt > lk) && gq[lk][128];
    end endgenerate
    wire [3:0] m_sel_c = lastv[0] ? 4'd1 : lastv[1] ? 4'd2 : lastv[2] ? 4'd3 : lastv[3] ? 4'd4 :
                         lastv[4] ? 4'd5 : lastv[5] ? 4'd6 : lastv[6] ? 4'd7 : lastv[7] ? 4'd8 : (gcnt >= 8'd8) ? 4'd8 : 4'd0;
    reg  [3:0] m_sel_r = 4'd0;
    always @(posedge clk) m_sel_r <= m_sel_c;
    wire [3:0] m_sel = gr_ok ? m_sel_r : 4'd0;
    wire         mv [0:7];
    wire [127:0] mp [0:7], mpm [0:7];               // mpm: the product when its multiplier delivers one
    wire         mv0 = mv[0];
    genvar pk;
    generate for (pk = 0; pk < 8; pk = pk + 1) begin : gpm
        assign mpm[pk] = mv[pk] ? mp[pk] : 128'd0;
    end endgenerate
    wire [127:0] Ynew = mpm[0] ^ mpm[1] ^ mpm[2] ^ mpm[3] ^ mpm[4] ^ mpm[5] ^ mpm[6] ^ mpm[7];
    wire       issue = g_busy && (m_sel != 4'd0) && (!g_phase || (mv0 && !g_last));
    // block j of a group of m blocks multiplies H^(m-j); block 0 also carries the running hash
    genvar mk;
    generate for (mk = 0; mk < 8; mk = mk + 1) begin : gmul
        wire [127:0] x = ((mk == 0) ? (mv0 ? Ynew : Y) : 128'd0) ^ gq[mk][127:0];
        wire [127:0] hp = (m_sel > mk) ? hv[m_sel - mk] : 128'd0;
        gfmul4 u (.clk(clk), .iv(issue && m_sel > mk), .a(x), .b(hp), .ov(mv[mk]), .p(mp[mk]));
    end endgenerate
    reg  [127:0] tg [0:7];                          // tag FIFO (per frame, in order)
    reg  [3:0]   tg_w = 0, tg_r = 0;
    initial for (fk = 0; fk < 8; fk = fk + 1) tg[fk] = 0;
    reg  [31:0]  c_fr = 0, c_esp = 0, c_bad = 0, c_stall = 0;
    wire e_esp = e_ctl[CTW-49];
    always @(posedge clk) begin
        gw <= gw + {5'd0, nblk}; gw_d <= gw; gw_d2 <= gw_d;
        // after an issue: new address -> RAM q next cycle -> registered the cycle after; the products arrive after 4
        gr_wait <= issue ? 2'd3 : (gr_wait != 2'd0 ? gr_wait - 2'd1 : 2'd0);
        if (e_v && e_j0) begin
            fi_ej0[fi_w[2:0]] <= bswap(ks0);
            fi_sa[fi_w[2:0]] <= e_sa;
            fi_w <= fi_w + 4'd1;
        end
        // received ICV and trailer bytes of the current frame; pushed to the fx ring with the last shifted word
        if (e_v) begin
            if (e_icv0 || e_icv1) fr_icv <= icv_acc;
            if (e_nhh)  fr_nh  <= e_word[8*e_nhofs +: 8];
            if (e_padh) fr_pad <= e_word[8*e_padofs +: 2];
            if (e_lastsw && e_esp) begin
                fx_icv[fx_w[2:0]] <= (e_icv0 || e_icv1) ? icv_acc : fr_icv;
                fx_nh[fx_w[2:0]] <= e_nhh ? e_word[8*e_nhofs +: 8] : fr_nh;
                fx_pad[fx_w[2:0]] <= e_padh ? e_word[8*e_padofs +: 2] : fr_pad;
                fx_w <= fx_w + 4'd1;
            end
        end
        // prefetch the key powers of the next frame-info entry (3 cycles per frame, frames are longer)
        case (pf_st)
            2'd0: if (pf_r != fi_w) begin
                gh_sa <= fi_sa[pf_r[2:0]];
                pf_st <= 2'd1;
            end
            2'd1: pf_st <= 2'd2;                    // RAM address settled, q next cycle
            default: begin
                for (fh = 1; fh <= 8; fh = fh + 1) fi_h[fh][pf_r[2:0]] <= q_h[fh];
                pf_r <= pf_r + 4'd1;
                pf_st <= 2'd0;
            end
        endcase
        if (issue) begin
            gr <= gr + {4'd0, m_sel};
            g_last <= gq[m_sel - 4'd1][128];
        end
        g_phase <= issue ? 1'b1 : (mv0 ? 1'b0 : g_phase);
        if (mv0) begin
            Y <= g_last ? 128'd0 : Ynew;
            if (g_last) begin                       // frame complete: expected tag = GHASH xor E(J0)
                tg[tg_w[2:0]] <= Ynew ^ fi_ej0[fi_r[2:0]];
                tg_w <= tg_w + 4'd1;
                fi_r <= fi_r + 4'd1;
            end
        end
    end

    // ------------------------------------------------------------------
    // Stage D2: the plaintext waits for the tag
    // ------------------------------------------------------------------
    wire [255:0]   g_in;
    wire [CTW-1:0] g_ctl;
    dlye #(256 + CTW, D2) d2 (.clk(clk), .en(en), .d({e_word, e_ctl}), .q({g_in, g_ctl}));

    // ------------------------------------------------------------------
    // Stages S / R: registered enable acting one cycle late; R is where the last word of an ESP frame waits for the
    // verdict (tag and received ICV present), the skid S takes the word in flight
    // ------------------------------------------------------------------
    wire         g_fresh = en && g_ctl[CTW-1];
    reg          s_v = 0;
    reg  [255:0] s_in = 0;
    reg  [CTW-1:0] s_ctl = 0;
    reg          rg_v = 0;
    reg  [255:0] rg_in = 0;
    reg  [CTW-1:0] rg_ctl = 0;
    wire rg_sop = rg_ctl[CTW-2];
    wire rg_ovalid = rg_ctl[CTW-37], rg_olast = rg_ctl[CTW-38];
    wire [5:0] rg_olb = rg_ctl[CTW-39 -: 6];
    wire [3:0] rg_s = rg_ctl[CTW-45 -: 4];
    wire rg_esp = rg_ctl[CTW-49], rg_err = rg_ctl[CTW-50], rg_lastsw = rg_ctl[0];
    wire [SAW-1:0] rg_sa = rg_ctl[1 +: SAW];
    wire         tag_ok = (tg_w != tg_r), fx_ok = (fx_w != fx_r);
    wire         rg_fin = rg_v && rg_esp && rg_lastsw;   // last shifted word of an ESP frame: verdict needed
    wire         r_stall = rg_fin && !(tag_ok && fx_ok);
    wire         h_emit  = rg_v && !r_stall;
    wire         r_free  = !rg_v || h_emit;
    wire         s_to_r  = r_free && s_v, g_to_r = r_free && !s_v && g_fresh, g_to_s = g_fresh && !g_to_r;
    wire         icv_good = (tg[tg_r[2:0]] == fx_icv[fx_r[2:0]]);   // computed tag == received ICV
    wire         bad = rg_fin && !icv_good;
    // sideband for the eop word: {esp, ok, next header, pad length, sa}
    wire [SAW+11:0] sb = {rg_esp && rg_lastsw, rg_esp && !bad, fx_nh[fx_r[2:0]], fx_pad[fx_r[2:0]], rg_sa};
    wire         fi_full = ((fi_w - fi_r) >= 4'd6); // ESP frames whose GHASH is pending: the 8-entry frame rings must not wrap
    always @(posedge clk) begin                     // (GHASH drains without en, so this cannot deadlock)
        en <= !afull && !gfull && !r_stall && !s_v && !fi_full;
        if (r_free) rg_v <= s_v || g_fresh;
        if (s_to_r) begin
            rg_in <= s_in; rg_ctl <= s_ctl;
        end else if (g_to_r) begin
            rg_in <= g_in; rg_ctl <= g_ctl;
        end
        if (g_to_s) begin
            s_v <= 1'b1; s_in <= g_in; s_ctl <= g_ctl;
        end else if (s_to_r) s_v <= 1'b0;
        if (r_stall) c_stall <= c_stall + 32'd1;
        if (h_emit && rg_fin) begin                 // verdict given: consume tag and received ICV
            tg_r <= tg_r + 4'd1;
            fx_r <= fx_r + 4'd1;
            if (!icv_good) c_bad <= c_bad + 32'd1;
        end
        if (h_emit && rg_sop) begin
            c_fr <= c_fr + 32'd1;
            if (rg_esp) c_esp <= c_esp + 32'd1;
        end
    end

    // ------------------------------------------------------------------
    // Stage R2: registered word with its verdict and sideband (the heads advanced at R)
    // ------------------------------------------------------------------
    reg          r2_v = 0, r2_sop = 0, r2_ovalid = 0, r2_olast = 0, r2_lastsw = 0, r2_err = 0, r2_bad = 0;
    reg  [5:0]   r2_olb = 0;
    reg  [3:0]   r2_s = 0;
    reg  [255:0] r2_in = 0;
    reg  [SAW+11:0] r2_sb = 0;
    always @(posedge clk) begin
        r2_v <= h_emit;
        if (h_emit) begin
            r2_sop <= rg_sop; r2_ovalid <= rg_ovalid; r2_olast <= rg_olast; r2_lastsw <= rg_lastsw; r2_err <= rg_err;
            r2_olb <= rg_olb; r2_s <= rg_s; r2_in <= rg_in; r2_bad <= bad; r2_sb <= sb;
        end
    end

    // ------------------------------------------------------------------
    // Stage H: shift back, output FIFO (64 entries, with the sideband on the eop word). Not store-and-forward: fwd
    // takes every word, so a frame is offered as soon as its first word is readable.
    // ------------------------------------------------------------------
    reg          h_hv = 0, h_hsop = 0, h_holast = 0, h_herr = 0;
    reg  [5:0]   h_holb = 0;
    reg  [3:0]   h_hs = 0;
    reg  [255:0] h_hold = 0;
    wire [511:0] h_win  = {r2_in, h_hold};
    wire [255:0] h_out  = h_win >> (8 * h_hs);
    wire [511:0] h_win2 = {256'd0, r2_in};
    wire [255:0] h_out2 = h_win2 >> (8 * r2_s);
    wire         emit_hold = r2_v && h_hv;
    wire         emit_new  = r2_v && r2_lastsw && r2_ovalid;
    localparam OW = 265 + SAW + 12;                 // FIFO word: sideband + err/sop/eop/lb/data
    reg  [6:0]   of_w = 0, of_r = 0;
    wire [6:0]   of_cnt = of_w - of_r;
    always @(posedge clk) afull <= (of_cnt > 7'd40);
    // the eop word carries the sideband and the ICV verdict in err (an eop produced from the held word takes them
    // from the arriving last word)
    wire [OW-1:0] w_hold = {(h_holast && r2_lastsw) ? r2_sb : {(SAW+12){1'b0}}, h_herr || (h_holast && r2_lastsw && r2_bad),
                            h_hsop, h_holast, h_holb, h_out};
    wire [OW-1:0] w_new  = {r2_sb, r2_err || r2_bad, r2_sop, r2_olast, r2_olb, h_out2};
    wire [6:0]   a_new = of_w + {6'd0, emit_hold};
    wire         we0 = (emit_hold && !of_w[0]) || (emit_new && !a_new[0]), we1 = (emit_hold && of_w[0]) || (emit_new && a_new[0]);
    wire [OW-1:0] wd0 = (emit_hold && !of_w[0]) ? w_hold : w_new, wd1 = (emit_hold && of_w[0]) ? w_hold : w_new;
    wire [4:0]   wa0 = (emit_hold && !of_w[0]) ? of_w[5:1] : a_new[5:1], wa1 = (emit_hold && of_w[0]) ? of_w[5:1] : a_new[5:1];
    wire [6:0]   of_rn = of_r + 7'd1;
    wire [OW-1:0] oq0, oq1;
    sdp_ram #(OW, 5) r_of0 (.clk(clk), .we(we0), .waddr(wa0), .wdata(wd0), .raddr(of_rn[0] ? of_r[5:1] : of_rn[5:1]), .q(oq0));
    sdp_ram #(OW, 5) r_of1 (.clk(clk), .we(we1), .waddr(wa1), .wdata(wd1), .raddr(of_rn[0] ? of_rn[5:1] : of_r[5:1]), .q(oq1));
    reg  [6:0]   of_wd = 0, of_wd2 = 0;             // entries readable two cycles after the write (see gcm_tx)
    wire [6:0]   of_cnt_rd = of_wd2 - of_r;
    always @(posedge clk) begin
        of_w <= of_w + {6'd0, emit_hold} + {6'd0, emit_new}; of_wd <= of_w; of_wd2 <= of_wd;
        if (r2_v) begin
            h_hv <= r2_ovalid && !r2_lastsw; h_hold <= r2_in; h_hsop <= r2_sop; h_holast <= r2_olast;
            h_holb <= r2_olb; h_hs <= r2_s; h_herr <= r2_err;
        end
        if (ov && ordy) of_r <= of_r + 7'd1;
    end
    assign ov = (of_cnt_rd != 7'd0);                // head and head+1 are always addressed: no bubble after a pop
    assign {sb_esp, sb_ok, sb_nh, sb_pad, sb_sa, oerr, osop, oeop, olb, od} = of_r[0] ? oq1 : oq0;
    assign n_frames = c_fr;
    assign n_esp = c_esp;
    assign n_bad = c_bad;
    assign n_ovf = c_ovf;
    assign dbg = {c_stall[15:0], gcnt, 1'b0, of_cnt};
endmodule
