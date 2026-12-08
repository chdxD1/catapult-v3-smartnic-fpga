`timescale 1ns/1ps
// gcm_rx against the Python reference (sim/vec_espd.txt): ESP frames (some with a corrupted ICV) and the same frames with
// a foreign SPI (pass through untouched), with random output back-pressure, idle cycles inside frames (the 40G MAC has one
// every ~32 words) and random inter-frame gaps. +rounds=N repeats the vector set N times (+gapp=P: idle probability P/256
// per word, default 16; +ifg=M: inter-frame gap 0..M cycles, default 63).
module tb_gcmd;
    reg clk = 0; always #3.1 clk = ~clk;
    reg rk_we = 0; reg [5:0] rk_sa = 0; reg [3:0] rk_st = 0; reg [127:0] rk_d = 0;
    reg sa_we = 0; reg [5:0] sa_wa = 0; reg [3:0] sa_ws = 0; reg [127:0] sa_wd = 0;
    reg iv = 0, isop = 0, ieop = 0, ierr = 0; reg [5:0] ilb = 0; reg [255:0] id = 0; wire irdy;
    wire ov, osop, oeop, oerr; wire [5:0] olb; wire [255:0] od; reg ordy = 0; wire [31:0] nf, ne, nb, dbg;
    wire sb_esp, sb_ok; wire [7:0] sb_nh; wire [1:0] sb_pad; wire [5:0] sb_sa;
    gcm_rx #(.SAW(6)) g (.clk(clk), .rk_we(rk_we), .rk_sa(rk_sa), .rk_st(rk_st), .rk_d(rk_d), .sa_we(sa_we), .sa_wa(sa_wa), .sa_ws(sa_ws), .sa_wd(sa_wd),
                         .iv(iv), .isop(isop), .ieop(ieop), .ierr(ierr), .ilb(ilb), .id(id), .irdy(irdy),
                         .ov(ov), .osop(osop), .oeop(oeop), .oerr(oerr), .olb(olb), .od(od), .sb_esp(sb_esp), .sb_ok(sb_ok), .sb_nh(sb_nh), .sb_pad(sb_pad), .sb_sa(sb_sa), .ordy(ordy),
                         .n_frames(nf), .n_esp(ne), .n_bad(nb), .n_ovf(), .dbg(dbg));
    integer ordy1 = 0; initial if (!$value$plusargs("ordy1=%d", ordy1)) ordy1 = 0;
    always @(negedge clk) ordy = ordy1 ? 1'b1 : (($random & 3) != 0);
    function [127:0] bswap; input [127:0] x; integer i; begin for (i = 0; i < 16; i = i + 1) bswap[8*i +: 8] = x[8*(15-i) +: 8]; end endfunction
    localparam EBM = 20'hFFFFF, ELM = 10'h3FF;                                           // rings for the expectations
    reg [7:0] eb [0:EBM]; integer eb_w = 0, eb_r = 0;
    integer elen [0:ELM]; reg eesp [0:ELM]; reg eok [0:ELM]; reg [7:0] enh [0:ELM]; reg [1:0] epad [0:ELM]; reg [5:0] esa [0:ELM]; integer el_w = 0, el_r = 0;
    integer nerr = 0, nrecv = 0, rpos = 0, ndrop = 0, ncut = 0; reg inf = 0;
    integer fm_n = 0; integer fm_pos [0:10]; reg [7:0] fm_got [0:10], fm_exp [0:10];
    // the engine may drop whole frames (input buffer full at the sop) or cut one (buffer full midway: err-flagged eop). The
    // checker resyncs: at a sop that does not match the expected frame it looks a few frames ahead; a cut frame is accepted
    // when the engine's overflow counter grew
    wire [31:0] novf = g.c_ovf; integer ovf_used = 0; integer dbg_sop = 0;                 // ovf_used: overflow events accounted for by drops and cuts initial if (!$value$plusargs("dbgsop=%d", dbg_sop)) dbg_sop = 0;
    function integer first_mismatch; input integer eidx; input integer ebase; input [255:0] d; input [5:0] lb; integer k, m; begin
        m = -1; for (k = 0; k < 32; k = k + 1) if (m < 0 && k < lb && k < elen[eidx & ELM] && d[8*k +: 8] !== eb[(ebase + k) & EBM]) m = k;
        first_mismatch = m;
    end endfunction
    always @(posedge clk) if (ov && ordy) begin
        if (osop && inf) begin nerr = nerr + 1; $display("sop inside a frame"); end
        if (!osop && !inf) begin nerr = nerr + 1; $display("word outside a frame"); end
        inf = !oeop;
        if (osop && el_r < el_w && first_mismatch(el_r, eb_r, od, oeop ? olb : 6'd32) >= 0) begin : resync
            integer k, base, hit; hit = 0; base = eb_r;
            for (k = 1; k <= 8 && !hit; k = k + 1) begin
                base = base + elen[(el_r + k - 1) & ELM];
                if (el_r + k < el_w && first_mismatch(el_r + k, base, od, oeop ? olb : 6'd32) < 0) begin hit = k; end
            end
            if (hit) begin
                if (ovf_used + hit > novf) begin nerr = nerr + 1; $display("t=%0t frame %0d: %0d expected frame(s) missing, only %0d overflow event(s) unaccounted", $time, nrecv, hit, novf - ovf_used); end
                eb_r = base; el_r = el_r + hit; ndrop = ndrop + hit; ovf_used = ovf_used + hit;
            end
        end
        // byte mismatches are collected per frame and only count when the frame turns out not to have been cut by an
        // overflow (the words before the terminator of a cut frame were processed with a wrong length)
        // a cut frame ends with the zero terminator word (lb 32, err); when it replaces a full last word the length still matches
        begin : chk integer k; reg cutw; cutw = oeop && oerr && el_r < el_w && (ovf_used < novf) && ((rpos + olb != elen[el_r & ELM]) || (olb == 6'd32 && od == 256'd0));
        for (k = 0; k < 32; k = k + 1) if (!oeop || k < olb) begin
            if (eb_r < eb_w && od[8*k +: 8] !== eb[eb_r & EBM]) begin if (fm_n < 11) begin fm_pos[fm_n] = rpos; fm_got[fm_n] = od[8*k +: 8]; fm_exp[fm_n] = eb[eb_r & EBM]; end fm_n = fm_n + 1; end
            eb_r = eb_r + 1; rpos = rpos + 1;
        end
        if (oeop) begin
            if (!cutw) begin : rep integer m; for (m = 0; m < fm_n && m < 11; m = m + 1) if (nerr + m < 12) $display("t=%0t frame %0d byte %0d: got %h exp %h", $time, nrecv, fm_pos[m], fm_got[m], fm_exp[m]); nerr = nerr + fm_n; end
            fm_n = 0;
        end end
        if (dbg_sop && osop) $display("t=%0t out frame %0d starts: exp #%0d len %0d esp %b ok %b", $time, nrecv, el_r, elen[el_r & ELM], eesp[el_r & ELM], eok[el_r & ELM]);
        if (dbg_sop && oeop) $display("t=%0t out frame %0d ends: len %0d err %b sb_esp %b sb_ok %b | exp #%0d len %0d; ovf %0d", $time, nrecv, rpos, oerr, sb_esp, sb_ok, el_r, elen[el_r & ELM], novf);
        if (oeop) begin
            if (el_r < el_w) begin
                if (oerr && ovf_used < novf && (rpos != elen[el_r & ELM] || (olb == 6'd32 && od == 256'd0))) begin ncut = ncut + 1; ovf_used = ovf_used + 1; end   // cut by an overflow
                else begin
                    if (rpos != elen[el_r & ELM]) begin nerr = nerr + 1; if (nerr < 12) $display("frame %0d: length %0d exp %0d", nrecv, rpos, elen[el_r & ELM]); end
                    if (sb_esp !== eesp[el_r & ELM] || (eesp[el_r & ELM] && (sb_ok !== eok[el_r & ELM] || oerr !== !eok[el_r & ELM] || (eok[el_r & ELM] && (sb_nh !== enh[el_r & ELM] || sb_pad !== epad[el_r & ELM] || sb_sa !== esa[el_r & ELM])))) || (!eesp[el_r & ELM] && oerr))
                        begin nerr = nerr + 1; if (nerr < 12) $display("frame %0d: sideband esp %b ok %b err %b nh %h pad %0d sa %0d  exp esp %b ok %b nh %h pad %0d sa %0d", nrecv, sb_esp, sb_ok, oerr, sb_nh, sb_pad, sb_sa, eesp[el_r & ELM], eok[el_r & ELM], enh[el_r & ELM], epad[el_r & ELM], esa[el_r & ELM]); end
                end
                eb_r = eb_r - rpos + elen[el_r & ELM]; el_r = el_r + 1;
            end
            nrecv = nrecv + 1; rpos = 0;
        end
    end
    integer fd, n, i, r, rounds, rd, gapp, ifg;
    reg [7:0] vsa; reg [255:0] vkey; reg [31:0] vsalt, vspi; reg [7:0] viplen, vok, vnh, vpad; reg [15:0] vlin, vlout;
    reg [12399:0] vfr, vout; reg [1919:0] vrk; reg [1023:0] vhp;
    reg [7:0] fb [0:1600]; integer flen;
    task send; input esp; input integer olen; integer pos, m; begin
        for (m = 0; m < olen; m = m + 1) begin eb[eb_w & EBM] = esp ? vout[8*(olen-1-m) +: 8] : fb[m]; eb_w = eb_w + 1; end
        elen[el_w & ELM] = olen; eesp[el_w & ELM] = esp; eok[el_w & ELM] = vok[0]; enh[el_w & ELM] = vnh; epad[el_w & ELM] = vpad[1:0]; esa[el_w & ELM] = n; el_w = el_w + 1;
        pos = 0;
        while (pos < flen) begin
            while (($random & 255) < gapp) begin @(negedge clk); iv = 0; @(posedge clk); end             // idle cycle inside the frame
            @(negedge clk); iv = 1; isop = (pos == 0); ieop = (flen - pos <= 32); ilb = ieop ? flen - pos : 32;
            for (m = 0; m < 32; m = m + 1) id[8*m +: 8] = (pos + m < flen) ? fb[pos + m] : 8'hAA;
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
            fd = $fopen("sim/vec_espd.txt", "r");
            if (fd == 0) begin $display("no vectors"); $finish; end
            for (n = 0; n < 48; n = n + 1) begin
                r = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h %h %h", vsa, vkey, vsalt, vspi, viplen, vlin, vfr, vok, vlout, vout, vnh, vpad, vrk, vhp);
                if (r != 14) begin $display("vector %0d: %0d fields", n, r); $finish; end
                flen = vlin;
                for (i = 0; i < flen; i = i + 1) fb[i] = vfr[8*(flen-1-i) +: 8];
                if (rd == 0) begin
                    for (i = 0; i < 15; i = i + 1) begin @(negedge clk); rk_we = 1; rk_sa = n; rk_st = i; rk_d = bswap(vrk[1919 - 128*i -: 128]); end
                    @(negedge clk); rk_we = 0;
                    @(negedge clk); sa_we = 1; sa_wa = n; sa_ws = 0; sa_wd = {vsalt, vspi, 1'b1, 63'd0};
                    for (i = 1; i <= 8; i = i + 1) begin @(negedge clk); sa_we = 1; sa_wa = n; sa_ws = i; sa_wd = vhp[1023 - 128*(i-1) -: 128]; end
                    @(negedge clk); sa_we = 0;
                end
                send(1, vlout);
                if (n % 3 == 1) begin                                                       // foreign SPI: not ours, passes untouched (byte 0 flipped too, so the checker can tell the copy from the original when a frame was dropped)
                    fb[64 + viplen + 2] = fb[64 + viplen + 2] ^ 8'h80; fb[0] = fb[0] ^ 8'h80; send(0, flen); fb[64 + viplen + 2] = fb[64 + viplen + 2] ^ 8'h80; fb[0] = fb[0] ^ 8'h80;
                end
            end
            $fclose(fd);
        end
        repeat (400) @(negedge clk);
        $display("rounds %0d gap p %0d/256 ifg 0..%0d: frames sent %0d received %0d dropped %0d cut %0d (overflows %0d) (esp %0d bad %0d) errors %0d | stalls %0d ghash fifo %0d out fifo %0d", rounds, gapp, ifg, el_w, nrecv, ndrop, ncut, novf, ne, nb, nerr, dbg[31:16], dbg[15:8], dbg[6:0]);
        // frames dropped at the very end have no successor to resync on: unaccounted overflow events may cover them. A cut
        // ESP frame fails its ICV check (nb grows), a dropped one never reaches the check (nb shrinks)
        if (nerr == 0 && nrecv + ndrop <= el_w && nrecv + ndrop + (novf - ovf_used) >= el_w && nb <= 6 * rounds + ncut && nb + ndrop + (novf - ovf_used) >= 6 * rounds) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
