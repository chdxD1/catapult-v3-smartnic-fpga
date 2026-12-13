// =====================================================================================================================
// aes.v - AES-256 encryption pipeline and GF(2^128) multiplier for the AES-GCM ESP engines (gcm.v)
//
// Both modules are the arithmetic cores of gcm_tx / gcm_rx (RFC 4106 ESP with AES-256-GCM):
//   aes256_pipe  one 128-bit block per cycle, 16 cycles latency; produces the CTR keystream blocks and E(J0)
//   gfmul4       one 128-bit GF(2^128) product per cycle, 4 cycles latency; eight of them form the GHASH of an engine
//
// Conventions
//   * Blocks and round keys are in wire order: byte i of a 128-bit value sits at bits [8i+7:8i] and is the i-th byte
//     on the wire (the engines byte-swap into the GCM bit order where that order matters, see bswap() in gcm.v).
//   * Round keys are expanded on the host and written per SA with {sa, stage} into 15 small RAMs; a block only carries
//     its SA number through the pipeline. The key RAMs are read with a read enable that follows the pipeline enable,
//     so a stalled pipeline keeps the right key next to its block.
//   * Both pipelines move on the shared engine enable (en) or unconditionally (gfmul4, whose results are collected
//     from a block FIFO and therefore need no stall).
// =====================================================================================================================

// ---------------------------------------------------------------------------------------------------------------------
// aes256_pipe: fully unrolled AES-256 encryption, one block per cycle, latency 16 cycles (en high).
//
// Stage k (k = 0..15) holds the state before round k's key is added; stage 0 is the input register, stage 1 applies
// AddRoundKey with round key 0, stages 2..15 apply rounds 1..14 (SubBytes, ShiftRows, MixColumns except in the last
// round, AddRoundKey). The round key for stage k comes from its own RAM, addressed with the SA number that travels one
// stage ahead of the block, so the key arrives in the same cycle as the block it belongs to (15 RAMs x 2^SAW x 128).
// ---------------------------------------------------------------------------------------------------------------------
module aes256_pipe #(parameter SAW = 8) (
    input  wire           clk,
    input  wire           en,                       // pipeline enable (the whole engine stalls together)
    // ---- round key writes (host, through the SA table) ----
    input  wire           rk_we,                    // write round key rk_d for stage rk_st (0..14) of SA rk_sa
    input  wire [SAW-1:0] rk_sa,
    input  wire [3:0]     rk_st,
    input  wire [127:0]   rk_d,
    // ---- block input ----
    input  wire           iv,                       // input block valid
    input  wire [SAW-1:0] isa,                      // SA whose keys encrypt it
    input  wire [127:0]   ib,                       // plaintext block (counter block in CTR mode)
    // ---- block output, 16 cycles later ----
    output reg            ov = 1'b0,
    output reg  [127:0]   ob = 128'd0
);
    `include "aes_sbox.v"

    // xtime: multiply a GF(2^8) element by x (= 2), AES polynomial 0x11b
    function [7:0] xt;
        input [7:0] a;
        xt = a[7] ? ({a[6:0], 1'b0} ^ 8'h1b) : {a[6:0], 1'b0};
    endfunction

    // One AES round without AddRoundKey: SubBytes, ShiftRows, MixColumns (skipped when last is set).
    // State byte i (wire order) is row i % 4 of column i / 4, as in FIPS-197.
    function [127:0] round;
        input [127:0] s;
        input         last;
        reg [7:0] b [0:15];
        reg [7:0] r [0:15];
        reg [7:0] a0, a1, a2, a3;
        integer i, c;
        begin
            for (i = 0; i < 16; i = i + 1) b[i] = aes_sbox(s[8*i +: 8]);                      // SubBytes
            for (i = 0; i < 16; i = i + 1) r[i] = b[(i + 4 * (i % 4)) % 16];                   // ShiftRows (row k left by k columns)
            if (!last) for (c = 0; c < 4; c = c + 1) begin                                     // MixColumns
                a0 = r[4*c]; a1 = r[4*c+1]; a2 = r[4*c+2]; a3 = r[4*c+3];
                r[4*c]   = xt(a0) ^ xt(a1) ^ a1 ^ a2 ^ a3;
                r[4*c+1] = a0 ^ xt(a1) ^ xt(a2) ^ a2 ^ a3;
                r[4*c+2] = a0 ^ a1 ^ xt(a2) ^ xt(a3) ^ a3;
                r[4*c+3] = xt(a0) ^ a0 ^ a1 ^ a2 ^ xt(a3);
            end
            for (i = 0; i < 16; i = i + 1) round[8*i +: 8] = r[i];
        end
    endfunction

    // ------------------------------------------------------------------
    // Pipeline registers: stage k holds the state before round k's key; the key RAM of stage k is addressed with the
    // SA one stage earlier, so rk[k] is valid in the cycle the block sits in stage k.
    // ------------------------------------------------------------------
    reg           v  [0:15];                        // valid per stage
    reg [SAW-1:0] sa [0:15];                        // SA number per stage
    reg [127:0]   st [0:15];                        // state per stage
    wire [127:0]  rk [0:14];                        // round key read for stage k
    integer k;
    initial for (k = 0; k < 16; k = k + 1) begin
        v[k] = 1'b0;
        sa[k] = {SAW{1'b0}};
        st[k] = 128'd0;
    end

    genvar g;
    generate for (g = 0; g < 15; g = g + 1) begin : key
        // the key moves with the block: read enable = pipeline enable, address = the SA one stage upstream
        sdp_ram_re #(128, SAW) r (
            .clk(clk), .we(rk_we && rk_st == g), .waddr(rk_sa), .wdata(rk_d),
            .re(en), .raddr(g == 0 ? isa : sa[g-1]), .q(rk[g])
        );
    end endgenerate

    always @(posedge clk) if (en) begin
        v[0] <= iv; sa[0] <= isa; st[0] <= ib;                                            // rk[0] arrives with it
        v[1] <= v[0]; sa[1] <= sa[0]; st[1] <= st[0] ^ rk[0];                             // AddRoundKey 0
        for (k = 2; k < 16; k = k + 1) begin                                               // rounds 1..14 (round 14 without MixColumns)
            v[k] <= v[k-1];
            sa[k] <= sa[k-1];
            st[k] <= round(st[k-1], k == 15) ^ rk[k-1];
        end
        ov <= v[15];
        ob <= st[15];
    end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// gfmul4: GF(2^128) multiplication as defined for GCM, latency 4 cycles, one product per cycle.
//
// GCM's bit order: bit 127 of the 128-bit number is the x^0 coefficient (the specification's "bit 0"), so both
// operands are bit-reversed on the way in and the product on the way out, and the arithmetic in between is the usual
// carry-less polynomial multiplication with the reduction by x^128 + x^7 + x^2 + x + 1.
//
// Stages
//   0  operand register (keeps the group-selection logic of the caller out of the partial-product stage)
//   1  nine 32x32 carry-less partial products (two-level Karatsuba: 128 = 2 x 64, 64 = 2 x 32), registered
//   2  recombination of the nine products into the 255-bit polynomial product, registered
//   3  reduction modulo the GCM polynomial, registered as the output
// ---------------------------------------------------------------------------------------------------------------------
module gfmul4 (
    input  wire         clk,
    input  wire         iv,                         // operands valid
    input  wire [127:0] a, b,                       // operands in GCM bit order
    output reg          ov = 1'b0,                  // product valid, 4 cycles after iv
    output reg  [127:0] p = 128'd0                  // product in GCM bit order
);
    // bit reversal: GCM bit order <-> polynomial coefficient order
    function [127:0] rev;
        input [127:0] x;
        integer i;
        begin
            for (i = 0; i < 128; i = i + 1) rev[i] = x[127-i];
        end
    endfunction

    // carry-less 32x32 -> 63-bit multiplication (polynomial multiplication over GF(2))
    function [62:0] clm32;
        input [31:0] x, y;
        integer i;
        begin
            clm32 = 63'd0;
            for (i = 0; i < 32; i = i + 1) if (y[i]) clm32 = clm32 ^ ({31'd0, x} << i);
        end
    endfunction

    // ------------------------------------------------------------------
    // Stage 0: operand register
    // ------------------------------------------------------------------
    reg          v0 = 1'b0;
    reg [127:0]  a0 = 128'd0, b0 = 128'd0;
    always @(posedge clk) begin
        v0 <= iv;
        a0 <= a;
        b0 <= b;
    end
    wire [127:0] ar = rev(a0), br = rev(b0);

    // ------------------------------------------------------------------
    // Stage 1: nine partial products. Outer Karatsuba level: the 64-bit halves (lo, hi, lo^hi) of each operand;
    // inner level: for each of those three pairs the 32-bit halves (lo, hi, lo^hi).
    // ------------------------------------------------------------------
    wire [63:0]  xa [0:2];
    wire [63:0]  ya [0:2];
    assign xa[0] = ar[63:0];  assign xa[1] = ar[127:64];  assign xa[2] = ar[63:0] ^ ar[127:64];
    assign ya[0] = br[63:0];  assign ya[1] = br[127:64];  assign ya[2] = br[63:0] ^ br[127:64];
    reg          v1 = 1'b0, v2 = 1'b0;
    reg  [62:0]  z [0:2][0:2];                      // z[h][k]: half pair h, 32-bit pair k (0 lo, 1 hi, 2 lo^hi)
    integer h, k;
    initial for (h = 0; h < 3; h = h + 1) for (k = 0; k < 3; k = k + 1) z[h][k] = 63'd0;
    always @(posedge clk) begin
        v1 <= v0;
        for (h = 0; h < 3; h = h + 1) begin
            z[h][0] <= clm32(xa[h][31:0], ya[h][31:0]);
            z[h][1] <= clm32(xa[h][63:32], ya[h][63:32]);
            z[h][2] <= clm32(xa[h][31:0] ^ xa[h][63:32], ya[h][31:0] ^ ya[h][63:32]);
        end
    end

    // ------------------------------------------------------------------
    // Stage 2: recombination. comb64 assembles a 64x64 product from its three 32x32 pieces (Karatsuba middle term
    // zm ^ z0 ^ z1 shifted by 32); the same formula one level up gives the 255-bit product from c0, c1, cm.
    // ------------------------------------------------------------------
    function [126:0] comb64;
        input [62:0] z0, z1, zm;
        comb64 = {64'd0, z0} ^ ({64'd0, z1} << 64) ^ ({64'd0, zm ^ z0 ^ z1} << 32);
    endfunction
    wire [126:0] c0 = comb64(z[0][0], z[0][1], z[0][2]),
                 c1 = comb64(z[1][0], z[1][1], z[1][2]),
                 cm = comb64(z[2][0], z[2][1], z[2][2]);
    reg  [254:0] pp = 255'd0;                       // the full polynomial product a(x) * b(x)
    always @(posedge clk) begin
        v2 <= v1;
        pp <= {128'd0, c0} ^ ({128'd0, c1} << 128) ^ ({128'd0, cm ^ c0 ^ c1} << 64);
    end

    // ------------------------------------------------------------------
    // Stage 3: reduction modulo x^128 + x^7 + x^2 + x + 1. The upper 127 bits folded in once (x^128 = x^7+x^2+x+1)
    // leave up to 134 bits; the six bits above 128 are folded in a second time.
    // ------------------------------------------------------------------
    reg [133:0] t;
    reg [127:0] r;
    always @* begin
        t = {6'd0, pp[127:0]} ^ {7'd0, pp[254:128]} ^ ({7'd0, pp[254:128]} << 1) ^ ({7'd0, pp[254:128]} << 2) ^ ({7'd0, pp[254:128]} << 7);
        r = t[127:0] ^ {122'd0, t[133:128]} ^ ({122'd0, t[133:128]} << 1) ^ ({122'd0, t[133:128]} << 2) ^ ({122'd0, t[133:128]} << 7);
    end
    always @(posedge clk) begin
        ov <= v2;
        p <= rev(r);
    end
endmodule
