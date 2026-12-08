`timescale 1ns/1ps
// aes256_pipe against the generated vectors (one block per cycle, each with its own SA), gfmul2 as GHASH over 4 blocks
module tb_aes;
    reg clk = 0; always #2.5 clk = ~clk;
    reg [2431:0] va [0:63]; reg [767:0] vg [0:63];
    function [127:0] bswap; input [127:0] x; integer i; begin for (i = 0; i < 16; i = i + 1) bswap[8*i +: 8] = x[8*(15-i) +: 8]; end endfunction
    reg rk_we = 0; reg [5:0] rk_sa = 0; reg [3:0] rk_st = 0; reg [127:0] rk_d = 0;
    reg iv = 0; reg [5:0] isa = 0; reg [127:0] ib = 0; wire ov; wire [127:0] ob;
    aes256_pipe #(.SAW(6)) a (.clk(clk), .en(1'b1), .rk_we(rk_we), .rk_sa(rk_sa), .rk_st(rk_st), .rk_d(rk_d), .iv(iv), .isa(isa), .ib(ib), .ov(ov), .ob(ob));
    reg gv = 0; reg [127:0] ga = 0, gb = 0; wire gov; wire [127:0] gp;
    gfmul4 m (.clk(clk), .iv(gv), .a(ga), .b(gb), .ov(gov), .p(gp));
    integer n, s, nerr = 0, nout = 0, lat = 0;
    reg [127:0] y;
    always @(posedge clk) if (ov) begin
        if (ob !== bswap(va[nout][127:0])) begin nerr = nerr + 1; if (nerr < 4) $display("aes vector %0d: got %h exp %h", nout, bswap(ob), va[nout][127:0]); end
        nout = nout + 1;
    end
    initial begin
        $readmemh("sim/vec_aes.hex", va); $readmemh("sim/vec_ghash.hex", vg);
        repeat (2) @(negedge clk);
        for (n = 0; n < 64; n = n + 1) for (s = 0; s < 15; s = s + 1) begin                          // round keys: byte 0 of the hex line first
            @(negedge clk); rk_we = 1; rk_sa = n; rk_st = s; rk_d = bswap(va[n][2431 - 256 - 128*s -: 128]);
        end
        @(negedge clk); rk_we = 0; repeat (2) @(negedge clk);
        for (n = 0; n < 64; n = n + 1) begin @(negedge clk); iv = 1; isa = n; ib = bswap(va[n][255:128]); end
        @(negedge clk); iv = 0;
        repeat (30) @(negedge clk);
        if (nout != 64) begin nerr = nerr + 1; $display("aes: %0d outputs", nout); end
        // GHASH: y = (((b0 h) ^ b1) h ...) for the 4 blocks, module latency 2
        for (n = 0; n < 64; n = n + 1) begin
            y = 0;
            for (s = 0; s < 4; s = s + 1) begin
                @(negedge clk); gv = 1; ga = y ^ vg[n][767 - 128 - 128*s -: 128]; gb = vg[n][767:640];
                @(negedge clk); gv = 0; @(negedge clk); @(negedge clk); @(negedge clk); @(posedge clk); #0.1; y = gp;
            end
            if (y !== vg[n][127:0]) begin nerr = nerr + 1; if (nerr < 6) $display("ghash vector %0d: got %h exp %h", n, y, vg[n][127:0]); end
        end
        $display("aes blocks %0d, ghash vectors 64, errors %0d", nout, nerr);
        if (nerr == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
