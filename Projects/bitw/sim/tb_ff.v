`timescale 1ns/1ps
// fw_fifo under an asynchronous clear: a frame half read when arst comes is terminated with one eop+err word, nothing else
// comes out while cleared, and frames after the release pass intact.
module tb_ff;
    reg wclk = 0, rclk = 0; always #2.48 wclk = ~wclk; always #3.1 rclk = ~rclk;
    reg arst = 1, iv = 0, isop = 0, ieop = 0; reg [5:0] ilb = 32; reg [255:0] id = 0; reg ordy = 0;
    wire ov, osop, oeop, oerr; wire [5:0] olb; wire [255:0] od; wire [198:0] odesc; wire [31:0] nin, ndrop, nlvl, nout;
    fw_fifo f (.wclk(wclk), .wclr(1'b0), .arst(arst), .iv(iv), .isop(isop), .ieop(ieop), .ierr(1'b0), .ilb(ilb), .id(id), .idesc({199{1'b1}}),
               .n_in(nin), .n_drop(ndrop), .n_level(nlvl), .rclk(rclk), .rclr(1'b0), .ov(ov), .osop(osop), .oeop(oeop), .oerr(oerr), .olb(olb), .od(od), .odesc(odesc), .ordy(ordy), .n_out(nout), .dbg());
    integer nwords = 0, nframes = 0, nerr = 0, errw = 0; reg inf = 0;
    always @(posedge rclk) if (ov && ordy) begin
        nwords = nwords + 1; if (oerr) errw = errw + 1;
        if (osop && inf) begin nerr = nerr + 1; $display("sop inside a frame"); end
        if (!osop && !inf) begin nerr = nerr + 1; $display("word outside a frame"); end
        inf = !oeop; if (oeop) nframes = nframes + 1;
    end
    task frame; input integer n; integer i; begin for (i = 0; i < n; i = i + 1) begin @(negedge wclk); iv = 1; isop = (i == 0); ieop = (i == n - 1); id = {8{i[31:0]}}; end @(negedge wclk); iv = 0; end endtask
    integer w0, f0;
    initial begin
        repeat (10) @(negedge wclk); arst = 0; repeat (20) @(negedge wclk);
        frame(6); frame(3); ordy = 1; repeat (60) @(negedge rclk);
        if (nframes != 2 || nwords != 9 || errw != 0) begin nerr = nerr + 1; $display("plain: frames %0d words %0d err %0d", nframes, nwords, errw); end
        // a long frame; the read side starts it, then the FIFO is cleared under it
        ordy = 0; frame(40); repeat (30) @(negedge rclk); ordy = 1; repeat (10) @(negedge rclk); ordy = 0;
        w0 = nwords; f0 = nframes; arst = 1; repeat (20) @(negedge rclk); ordy = 1; repeat (40) @(negedge rclk);
        if (nframes != f0 + 1 || nwords != w0 + 1 || errw != 1 || !(f.inframe == 0)) begin nerr = nerr + 1; $display("flush: frames %0d/%0d words %0d/%0d err %0d inframe %b", nframes, f0 + 1, nwords, w0 + 1, errw, f.inframe); end
        frame(5);                                                     // written while cleared: dropped
        repeat (40) @(negedge rclk);
        if (nwords != w0 + 1 || nlvl != 0) begin nerr = nerr + 1; $display("while cleared: words %0d level %0d", nwords, nlvl); end
        arst = 0; repeat (20) @(negedge wclk);
        w0 = nwords; f0 = nframes; frame(7); frame(2); repeat (60) @(negedge rclk);
        if (nframes != f0 + 2 || nwords != w0 + 9 || errw != 1) begin nerr = nerr + 1; $display("after: frames %0d words %0d err %0d", nframes - f0, nwords - w0, errw); end
        $display("frames %0d words %0d err words %0d dropped %0d errors %0d", nframes, nwords, errw, ndrop, nerr);
        if (nerr == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
