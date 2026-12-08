// AES-256 encryption pipeline and GF(2^128) multiplier for AES-GCM (RFC 4106 ESP). One 128-bit block per cycle.
// Bytes are in wire order (byte i = bits [8i+7:8i]) for blocks and round keys. The round keys are not pipelined with the
// data: every stage reads its own round-key RAM with the SA of the block arriving there (15 RAMs x 2^SAW entries x 128
// bits, written by the host as {sa, stage}), so a block carries only its SA number. Latency: 16 cycles.
module aes256_pipe #(parameter SAW = 8) (
    input  wire           clk,
    input  wire           en,                       // pipeline enable (the whole engine stalls together)
    input  wire           rk_we,                    // round key write: stage 0..14 of SA rk_sa
    input  wire [SAW-1:0] rk_sa,
    input  wire [3:0]     rk_st,
    input  wire [127:0]   rk_d,
    input  wire           iv,
    input  wire [SAW-1:0] isa,
    input  wire [127:0]   ib,
    output reg            ov = 1'b0,
    output reg  [127:0]   ob = 128'd0
);
    `include "aes_sbox.v"
    function [7:0] xt; input [7:0] a; xt = a[7] ? ({a[6:0], 1'b0} ^ 8'h1b) : {a[6:0], 1'b0}; endfunction
    function [127:0] round; input [127:0] s; input last; reg [7:0] b [0:15]; reg [7:0] r [0:15]; reg [7:0] a0, a1, a2, a3; integer i, c; begin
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
    end endfunction
    // stage k holds the state before round k's key; the key RAM of stage k is addressed with the SA one stage earlier
    reg           v [0:15];
    reg [SAW-1:0] sa [0:15];
    reg [127:0]   st [0:15];
    wire [127:0]  rk [0:14];
    integer k;
    initial for (k = 0; k < 16; k = k + 1) begin v[k] = 1'b0; sa[k] = {SAW{1'b0}}; st[k] = 128'd0; end
    genvar g;
    generate for (g = 0; g < 15; g = g + 1) begin : key
        sdp_ram_re #(128, SAW) r (.clk(clk), .we(rk_we && rk_st == g), .waddr(rk_sa), .wdata(rk_d), .re(en), .raddr(g == 0 ? isa : sa[g-1]), .q(rk[g]));   // the key moves with the block
    end endgenerate
    always @(posedge clk) if (en) begin
        v[0] <= iv; sa[0] <= isa; st[0] <= ib;                                            // rk[0] arrives with it
        v[1] <= v[0]; sa[1] <= sa[0]; st[1] <= st[0] ^ rk[0];                             // AddRoundKey 0
        for (k = 2; k < 16; k = k + 1) begin v[k] <= v[k-1]; sa[k] <= sa[k-1]; st[k] <= round(st[k-1], k == 15) ^ rk[k-1]; end   // rounds 1..14
        ov <= v[15]; ob <= st[15];
    end
endmodule

// GF(2^128) multiply of GCM (the specification's bit order: bit 127 of the 128-bit number is the x^0 coefficient), three
// pipeline stages after an operand register: the nine 32x32 carry-less partial products of a two-level Karatsuba
// (registered), their recombination to the 255-bit product (registered), the reduction by x^128 + x^7 + x^2 + x + 1.
// Latency 4 (the operand register keeps the group-selection logic in front of it out of the partial-product stage).
module gfmul4 (
    input  wire         clk,
    input  wire         iv,
    input  wire [127:0] a, b,
    output reg          ov = 1'b0,
    output reg  [127:0] p = 128'd0
);
    function [127:0] rev; input [127:0] x; integer i; begin for (i = 0; i < 128; i = i + 1) rev[i] = x[127-i]; end endfunction
    function [62:0] clm32; input [31:0] x, y; integer i; begin clm32 = 63'd0; for (i = 0; i < 32; i = i + 1) if (y[i]) clm32 = clm32 ^ ({31'd0, x} << i); end endfunction
    reg          v0 = 1'b0; reg [127:0] a0 = 128'd0, b0 = 128'd0;
    always @(posedge clk) begin v0 <= iv; a0 <= a; b0 <= b; end
    wire [127:0] ar = rev(a0), br = rev(b0);
    // operands of the nine partial products: for each 64-bit half pair (lo, hi, lo^hi) the three 32-bit pairs (lo, hi, lo^hi)
    wire [63:0]  xa [0:2]; wire [63:0] ya [0:2];
    assign xa[0] = ar[63:0]; assign xa[1] = ar[127:64]; assign xa[2] = ar[63:0] ^ ar[127:64];
    assign ya[0] = br[63:0]; assign ya[1] = br[127:64]; assign ya[2] = br[63:0] ^ br[127:64];
    reg          v1 = 1'b0, v2 = 1'b0;
    reg  [62:0]  z [0:2][0:2];                                     // z[h][k]: half pair h, 32-bit pair k (0 lo, 1 hi, 2 lo^hi)
    integer h, k;
    initial for (h = 0; h < 3; h = h + 1) for (k = 0; k < 3; k = k + 1) z[h][k] = 63'd0;
    always @(posedge clk) begin
        v1 <= v0;
        for (h = 0; h < 3; h = h + 1) begin
            z[h][0] <= clm32(xa[h][31:0], ya[h][31:0]); z[h][1] <= clm32(xa[h][63:32], ya[h][63:32]); z[h][2] <= clm32(xa[h][31:0] ^ xa[h][63:32], ya[h][31:0] ^ ya[h][63:32]);
        end
    end
    function [126:0] comb64; input [62:0] z0, z1, zm; comb64 = {64'd0, z0} ^ ({64'd0, z1} << 64) ^ ({64'd0, zm ^ z0 ^ z1} << 32); endfunction
    wire [126:0] c0 = comb64(z[0][0], z[0][1], z[0][2]), c1 = comb64(z[1][0], z[1][1], z[1][2]), cm = comb64(z[2][0], z[2][1], z[2][2]);
    reg  [254:0] pp = 255'd0;
    always @(posedge clk) begin v2 <= v1; pp <= {128'd0, c0} ^ ({128'd0, c1} << 128) ^ ({128'd0, cm ^ c0 ^ c1} << 64); end
    reg [133:0] t; reg [127:0] r;
    always @* begin
        t = {6'd0, pp[127:0]} ^ {7'd0, pp[254:128]} ^ ({7'd0, pp[254:128]} << 1) ^ ({7'd0, pp[254:128]} << 2) ^ ({7'd0, pp[254:128]} << 7);
        r = t[127:0] ^ {122'd0, t[133:128]} ^ ({122'd0, t[133:128]} << 1) ^ ({122'd0, t[133:128]} << 2) ^ ({122'd0, t[133:128]} << 7);
    end
    always @(posedge clk) begin ov <= v2; p <= rev(r); end
endmodule
