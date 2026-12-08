`timescale 1ns/1ps
// gcm_tx against the Python ESP reference (sim/vec_esp.txt): every vector gets its own SA; frames go in with idle cycles
// inside them and random inter-frame gaps (+rounds=N +gapp=P +ifg=M as in tb_gcmd), random output back-pressure; pass-through
// frames (no command) are interleaved and must come out unchanged, and the output must never pause inside a frame.
module tb_gcm;
    reg clk = 0; always #3.1 clk = ~clk;
    reg rk_we = 0; reg [5:0] rk_sa = 0; reg [3:0] rk_st = 0; reg [127:0] rk_d = 0;
    reg sa_we = 0; reg [5:0] sa_wa = 0; reg [2:0] sa_ws = 0; reg [127:0] sa_wd = 0;
    reg iv = 0, isop = 0, ieop = 0, ierr = 0; reg [5:0] ilb = 0; reg [255:0] id = 0; wire irdy;
    reg ic_esp = 0; reg [5:0] ic_sa = 0; reg [13:0] ic_p = 0, ic_len = 0; reg [7:0] ic_nh = 0; reg [63:0] ic_seq = 0; reg [31:0] ic_spi = 0, ic_salt = 0;
    wire ov, osop, oeop, oerr; wire [5:0] olb; wire [255:0] od; reg ordy = 0; wire [31:0] nf, ne, dbg;
    gcm_tx #(.SAW(6)) g (.clk(clk), .rk_we(rk_we), .rk_sa(rk_sa), .rk_st(rk_st), .rk_d(rk_d), .sa_we(sa_we), .sa_wa(sa_wa), .sa_ws(sa_ws), .sa_wd(sa_wd),
                         .iv(iv), .isop(isop), .ieop(ieop), .ierr(ierr), .ilb(ilb), .id(id), .irdy(irdy),
                         .ic_esp(ic_esp), .ic_sa(ic_sa), .ic_p(ic_p), .ic_len(ic_len), .ic_nh(ic_nh), .ic_seq(ic_seq), .ic_spi(ic_spi), .ic_salt(ic_salt),
                         .ov(ov), .osop(osop), .oeop(oeop), .oerr(oerr), .olb(olb), .od(od), .ordy(ordy), .n_frames(nf), .n_esp(ne), .dbg(dbg));
    always @(negedge clk) ordy = ($random & 3) != 0;
    function [127:0] bswap; input [127:0] x; integer i; begin for (i = 0; i < 16; i = i + 1) bswap[8*i +: 8] = x[8*(15-i) +: 8]; end endfunction
    // expectations: a queue of frames (bytes) in order
    localparam EBM = 20'hFFFFF, ELM = 10'h3FF;                                           // rings for the expectations
    reg [7:0] eb [0:EBM]; integer eb_w = 0, eb_r = 0; integer elen [0:ELM]; integer el_w = 0, el_r = 0;
    integer nerr = 0, nrecv = 0, rpos = 0; reg inf = 0;
    integer ngap = 0;
    always @(posedge clk) if (inf && !ov) begin ngap = ngap + 1; if (ngap < 4) $display("t=%0t gap inside a frame at the output (the MAC cannot pause mid-frame)", $time); end
    always @(posedge clk) if (ov && ordy) begin
        if (osop && inf) begin nerr = nerr + 1; $display("sop inside a frame"); end
        if (!osop && !inf) begin nerr = nerr + 1; $display("word outside a frame"); end
        inf = !oeop;
        begin : chk integer k; for (k = 0; k < 32; k = k + 1) if (!oeop || k < olb) begin
            if (eb_r < eb_w && od[8*k +: 8] !== eb[eb_r & EBM]) begin nerr = nerr + 1; if (nerr < 12) $display("t=%0t frame %0d byte %0d: got %h exp %h", $time, nrecv, rpos, od[8*k +: 8], eb[eb_r & EBM]); end
            eb_r = eb_r + 1; rpos = rpos + 1;
        end end
        if (oeop) begin
            if (el_r < el_w && rpos != elen[el_r & ELM]) begin nerr = nerr + 1; if (nerr < 12) $display("frame %0d: length %0d exp %0d", nrecv, rpos, elen[el_r & ELM]); end
            if (el_r < el_w) begin eb_r = eb_r - rpos + elen[el_r & ELM]; el_r = el_r + 1; end
            nrecv = nrecv + 1; rpos = 0;
        end
    end
    // vectors
    integer fd, n, i, r, nvec = 0, rounds, rd, gapp, ifg;
    reg [7:0] vsa; reg [255:0] vkey; reg [31:0] vsalt, vspi; reg [63:0] vseq; reg [15:0] vp, vlen; reg [7:0] vnh;
    reg [12111:0] vfr; reg [12399:0] vout; reg [1919:0] vrk; reg [511:0] vhp;
    reg [7:0] fb [0:1600]; integer flen, olen, lpay, pad;
    task send; input esp; input integer len; integer pos, m; begin
        for (m = 0; m < len; m = m + 1) begin eb[eb_w & EBM] = esp ? vout[8*(olen-1-m) +: 8] : fb[m]; eb_w = eb_w + 1; end
        elen[el_w & ELM] = len; el_w = el_w + 1;
        pos = 0;
        while (pos < flen) begin
            while (($random & 255) < gapp) begin @(negedge clk); iv = 0; @(posedge clk); end             // idle cycle inside the frame
            @(negedge clk); iv = 1; isop = (pos == 0); ieop = (flen - pos <= 32); ilb = ieop ? flen - pos : 32;
            for (m = 0; m < 32; m = m + 1) id[8*m +: 8] = (pos + m < flen) ? fb[pos + m] : 8'hAA;   // garbage beyond lb must be ignored
            ic_esp = esp; ic_sa = n; ic_p = vp; ic_len = flen; ic_nh = vnh; ic_seq = vseq; ic_spi = vspi; ic_salt = vsalt;
            @(posedge clk); while (!irdy) @(posedge clk);
            pos = pos + 32;
        end
        @(negedge clk); iv = 0; isop = 0; ieop = 0;
        repeat ($random & ifg) @(posedge clk);                                                           // inter-frame gap
    end endtask
    initial begin
        if (!$value$plusargs("rounds=%d", rounds)) rounds = 1;
        if (!$value$plusargs("gapp=%d", gapp)) gapp = 16;
        if (!$value$plusargs("ifg=%d", ifg)) ifg = 63;
        repeat (3) @(negedge clk);
        for (rd = 0; rd < rounds; rd = rd + 1) begin
            fd = $fopen("sim/vec_esp.txt", "r");
            if (fd == 0) begin $display("no vectors"); $finish; end
            for (n = 0; n < 48; n = n + 1) begin
                r = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h", vsa, vkey, vsalt, vspi, vseq, vp, vnh, vlen, vfr, vout, vrk, vhp);
                if (r != 12) begin $display("vector %0d: %0d fields", n, r); $finish; end
                flen = vlen; lpay = flen - vp; pad = (4 - ((lpay + 2) % 4)) % 4; olen = vp + lpay + pad + 2 + 16;
                for (i = 0; i < flen; i = i + 1) fb[i] = vfr[8*(flen-1-i) +: 8];
                if (rd == 0) begin
                    for (i = 0; i < 15; i = i + 1) begin @(negedge clk); rk_we = 1; rk_sa = n; rk_st = i; rk_d = bswap(vrk[1919 - 128*i -: 128]); end
                    @(negedge clk); rk_we = 0;
                    for (i = 1; i <= 4; i = i + 1) begin @(negedge clk); sa_we = 1; sa_wa = n; sa_ws = i; sa_wd = vhp[511 - 128*(i-1) -: 128]; end
                    @(negedge clk); sa_we = 0;
                end
                send(1, olen);
                if (n % 3 == 1) send(0, flen);                       // the same frame untouched
                nvec = nvec + 1;
            end
            $fclose(fd);
        end
        repeat (400) @(negedge clk);
        $display("rounds %0d gap p %0d/256 ifg 0..%0d: frames sent %0d received %0d (esp %0d) errors %0d | stalls %0d ghash fifo %0d out fifo %0d", rounds, gapp, ifg, el_w, nrecv, ne, nerr, dbg[31:16], dbg[15:8], dbg[6:0]);
        $display("mid-frame gaps %0d", ngap);
        if (nerr == 0 && nrecv == el_w && ngap == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
