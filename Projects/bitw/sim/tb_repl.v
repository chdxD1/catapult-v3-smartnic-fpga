`timescale 1ns/1ps
// fw_repl: pass-through frames stay byte- and descriptor-exact under random back-pressure; replicated frames come out
// once per flood-list entry with that entry's VTEP IP / MAC in the descriptor; empty lists and over-long frames are dropped.
module tb_repl;
    reg clk = 0; always #3.1 clk = ~clk;
    localparam DEPTH = 8;                                   // small buffer so that an over-long frame is easy to make
    reg tw_we = 0; reg [3:0] tw_sel = 0; reg [15:0] tw_addr = 0; reg [127:0] tw_data = 0;
    task tw; input [3:0] sel; input [15:0] addr; input [127:0] data; begin @(negedge clk); tw_we = 1; tw_sel = sel; tw_addr = addr; tw_data = data; @(negedge clk); tw_we = 0; end endtask
    reg iv = 0, isop = 0, ieop = 0, ierr = 0; reg [5:0] ilb = 0; reg [255:0] id = 0; reg [198:0] idesc = 0; wire irdy;
    wire ov, osop, oeop, oerr; wire [5:0] olb; wire [255:0] od; wire [198:0] odesc; reg ordy = 0; wire [31:0] ncop, ndrop;
    fw_repl #(.DEPTH(DEPTH)) r (.clk(clk), .clr(1'b0), .tw_we(tw_we), .tw_sel(tw_sel), .tw_addr(tw_addr), .tw_data(tw_data),
        .iv(iv), .isop(isop), .ieop(ieop), .ierr(ierr), .ilb(ilb), .id(id), .idesc(idesc), .irdy(irdy),
        .ov(ov), .osop(osop), .oeop(oeop), .oerr(oerr), .olb(olb), .od(od), .odesc(odesc), .ordy(ordy), .n_copies(ncop), .n_drop(ndrop));
    always @(negedge clk) ordy = ($random & 3) != 0;
    // expectations
    reg [264:0] ew [0:8191]; reg [198:0] ed [0:1023]; integer ewn = 0, ewr = 0, edn = 0, edr = 0, nerr = 0, nfr = 0;
    reg [264:0] fw [0:63]; integer fwn;                    // the frame being built
    task push_frame; input [198:0] d; integer i; begin for (i = 0; i < fwn; i = i + 1) begin ew[ewn] = fw[i]; ewn = ewn + 1; end ed[edn] = d; edn = edn + 1; end endtask
    always @(posedge clk) if (ov && ordy) begin
        if (osop) begin
            if (edr >= edn) begin nerr = nerr + 1; $display("t=%0t unexpected frame", $time); end
            else if (odesc !== ed[edr]) begin nerr = nerr + 1; $display("t=%0t frame %0d desc %h\n          exp %h", $time, edr, odesc, ed[edr]); end
            edr = edr + 1; nfr = nfr + 1;
        end
        if (ewr >= ewn) begin nerr = nerr + 1; end
        else if ({oerr, osop, oeop, olb, od} !== ew[ewr]) begin nerr = nerr + 1; if (nerr < 10) $display("t=%0t word %0d: %h\n   exp %h", $time, ewr, {oerr, osop, oeop, olb, od}, ew[ewr]); end
        ewr = ewr + 1;
    end
    // source: a frame of n words with descriptor d; expect copies per list (ncopies with the given entries) or pass-through
    function [198:0] D; input [3:0] act; input [31:0] rip; input [47:0] rmac; input repl; input [11:0] fl; input [13:0] len;
        D = {fl, repl, len, 1'b0, rmac, rip, 48'h0000000000A1, 24'd10100, 3'd0, 12'd0, act}; endfunction
    reg [31:0] lip [0:3]; reg [47:0] lmac [0:3];
    task send; input integer n; input [198:0] d; input integer ncopies; input integer lstart; integer i, c; begin
        for (i = 0; i < n; i = i + 1) begin
            fw[i] = {$random, $random, $random, $random, $random, $random, $random, $random, $random}; fw[i][264] = 0; fw[i][263] = (i == 0); fw[i][262] = (i == n - 1);
            fw[i][261:256] = (i == n - 1) ? (($random & 31) + 1) : 32;
        end
        fwn = n;
        if (ncopies < 0) push_frame(d);                                    // pass-through
        else for (c = 0; c < ncopies; c = c + 1) push_frame({13'd0, d[185:171], lmac[lstart + c], lip[lstart + c], d[90:0]});
        for (i = 0; i < n; i = i + 1) begin
            @(negedge clk); iv = 1; {ierr, isop, ieop, ilb, id} = fw[i]; idesc = d;
            @(posedge clk); while (!irdy) @(posedge clk);              // the word is taken at the edge where irdy is seen
        end
        @(negedge clk); iv = 0; repeat ($random & 3) @(negedge clk);
    end endtask
    integer t, n;
    initial begin
        lip[0] = 32'hC0A85A02; lmac[0] = 48'h7CFE90B4B580; lip[1] = 32'hC0A85A03; lmac[1] = 48'h7CFE90B4B581; lip[2] = 32'hC0A85A04; lmac[2] = 48'h7CFE90B4B582;
        lip[3] = 32'hC0A85A09; lmac[3] = 48'h7CFE90B4B589;
        repeat (3) @(negedge clk);
        tw(12, 16, {46'd0, 1'b0, 1'b1, lmac[0], lip[0]}); tw(12, 17, {46'd0, 1'b0, 1'b1, lmac[1], lip[1]}); tw(12, 18, {46'd0, 1'b1, 1'b1, lmac[2], lip[2]});   // list at 16: 3 entries
        tw(12, 32, {46'd0, 1'b1, 1'b1, lmac[3], lip[3]});                                                                                             // list at 32: 1 entry
        repeat (3) @(negedge clk);
        send(3, D(0, 0, 0, 0, 0, 80), -1, 0);                           // plain frame passes
        send(5, D(5, 0, 0, 1, 16, 150), 3, 0);                          // 3 copies
        send(1, D(5, 0, 0, 1, 32, 40), 1, 3);                           // single-word frame, 1 copy
        send(2, D(5, 0, 0, 1, 48, 60), 0, 0);                           // empty list -> dropped
        send(DEPTH, D(5, 0, 0, 1, 16, 250), 3, 0);                      // exactly fits
        send(DEPTH + 1, D(5, 0, 0, 1, 16, 280), 0, 0);                  // too long -> dropped
        send(4, D(0, 0, 0, 0, 0, 100), -1, 0);                          // plain again
        for (t = 0; t < 200; t = t + 1) begin
            n = ($random & 7) + 1;
            case (($random & 32'h7fffffff) % 4)
                0: send(n, D(0, 0, 0, 0, 0, 32 * n), -1, 0);
                1: send(n, D(5, 0, 0, 1, 16, 32 * n), 3, 0);
                2: send(n, D(5, 0, 0, 1, 32, 32 * n), 1, 3);
                3: send(n, D(6, 0, 0, 0, 0, 32 * n), -1, 0);
            endcase
        end
        repeat (300) @(negedge clk);
        $display("frames %0d (expected %0d) words %0d/%0d errors %0d | copies %0d dropped long %0d empty %0d", nfr, edn, ewr, ewn, nerr, ncop, ndrop >> 16, ndrop & 16'hFFFF);
        if (nerr == 0 && nfr == edn && ewr == ewn && (ndrop >> 16) == 1 && (ndrop & 16'hFFFF) == 1) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
