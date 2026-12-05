`timescale 1ns/1ps
module tb_pz;   // one frame through tx_mac -> pcs_tx -> lanes -> align -> rx_mac, with tracing
    reg clk = 0; always #2.482 clk = ~clk;
    reg pzreq = 0;
    reg sv = 0, ssop = 0, seop = 0; reg [5:0] slb = 32; reg [255:0] sd = 0; wire srdy;
    wire gv; wire [263:0] gd; wire gpop;
    tx_mac tx (.clk(clk), .iv(sv), .isop(ssop), .ieop(seop), .ierr(1'b0), .ilb(slb), .id(sd), .irdy(srdy), .pause_req(pzreq), .pause_quanta(16'hFFFF), .hold_req(1'b0), .hold_quanta(16'd0), .quantum_cycles(4'd2), .src_mac(48'h02CA7A000001),
               .gv(gv), .gd(gd), .gpop(gpop), .clr(1'b0), .n_frames(), .n_pause(), .dbg());
    wire [63:0] a0, a1, a2, a3;
    pcs_tx p (.clk(clk), .no_am(1'b0), .txinv(4'b0), .src_valid(gv), .src_data(gd), .src_pop(gpop), .txd0(a0), .txd1(a1), .txd2(a2), .txd3(a3), .n_groups());
    wire [63:0] la [0:3]; assign la[0] = a0; assign la[1] = a1; assign la[2] = a2; assign la[3] = a3;
    wire [3:0] av, aam, alk; wire [263:0] ablk; wire [7:0] aml;
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : ra
        pcs_rx_lane u (.clk(clk), .rxd(la[i]), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(av[i]), .blk(ablk[66*i +: 66]), .is_am(aam[i]), .am_lane(aml[2*i +: 2]), .lock(alk[i]), .cnt_am(), .cnt_bad(), .cnt_blk());
    end endgenerate
    wire agv; wire [263:0] agd; wire aal;
    pcs_rx_align al (.clk(clk), .lclk({4{clk}}), .lval(av), .lblk(ablk), .lam(aam), .lamlane(aml), .llock(alk), .clr(1'b0), .gvalid(agv), .gdata(agd), .aligned(aal), .lanemap(), .n_align_loss(), .n_amgroups());
    wire fv, fsop, feop, ferr; wire [5:0] flb; wire [255:0] fd; wire [31:0] nf, ncrc, nctrl, nshort;
    rx_mac rx (.clk(clk), .gvalid(agv), .gdata(agd), .clr(1'b0), .fv(fv), .fd(fd), .fsop(fsop), .feop(feop), .ferr(ferr), .flb(flb), .n_frames(nf), .n_crc_err(ncrc), .n_ctrl(nctrl), .n_short(nshort), .pz_valid(), .pz_quanta());
    function [31:0] crc_byte; input [31:0] c; input [7:0] b; integer j; begin crc_byte = c ^ {24'd0, b}; for (j = 0; j < 8; j = j + 1) crc_byte = (crc_byte >> 1) ^ (crc_byte[0] ? 32'hEDB88320 : 32'd0); end endfunction
    integer L, m, pos, w; reg [31:0] c; reg [7:0] fb [0:2047];
    task send_frame; input integer len; begin
        c = 32'hFFFFFFFF; for (m = 0; m < len; m = m + 1) begin fb[m] = (m * 7 + 3) & 8'hFF; c = crc_byte(c, fb[m]); end
        pos = 0;
        while (pos < len) begin
            @(negedge clk); sv = 1; ssop = (pos == 0); seop = (len - pos <= 32); slb = seop ? len - pos : 32;
            for (m = 0; m < 32; m = m + 1) sd[8*m +: 8] = (pos + m < len) ? fb[pos + m] : 8'h00;
            @(posedge clk); while (!srdy) @(posedge clk);
            pos = pos + 32;
        end
        @(negedge clk); sv = 0;
    end endtask
    // checker: compare received bytes with fb[], count per-length failures
    integer rpos = 0, bad = 0, k2, got_frames = 0, cur_len = 0, fails = 0;
    reg frame_bad = 0;
    always @(posedge clk) if (fv) begin
        if (fsop) begin rpos = 0; frame_bad = 0; end
        for (k2 = 0; k2 < 32; k2 = k2 + 1) if (!feop || k2 < flb) begin
            if (rpos >= cur_len || fd[8*k2 +: 8] !== fb[rpos]) frame_bad = 1;
            rpos = rpos + 1;
        end
        if (feop) begin
            got_frames = got_frames + 1;
            if (rpos != cur_len || ferr) frame_bad = 1;
            if (frame_bad) begin fails = fails + 1; $display("len %0d: BAD (got %0d bytes, err %b)", cur_len, rpos, ferr); end
        end
    end
    integer len, prevcnt;
    always @(posedge clk) if (gv && gpop) $display("t=%0t TX grp: %b %016h | %b %016h | %b %016h | %b %016h", $time, gd[65:64], gd[63:0], gd[131:130], gd[129:66], gd[197:196], gd[195:132], gd[263:262], gd[261:198]);
    always @(posedge clk) if (rx.w_v) $display("t=%0t   rx q: sop %b eop %b lb %0d data %064h", $time, rx.w_sop, rx.w_eop, rx.w_lb, rx.w_d);
    always @(posedge clk) if (rx.fin_v) $display("t=%0t   rx crc_out %08h (residue debb20e3)", $time, rx.crc_out);
    always @(posedge clk) if (tx.adv && tx.v1 && tx.eop1) $display("t=%0t   tx stage1 eop lb1 %0d cf1 %08h", $time, tx.lb1, tx.cf1);
    always @(posedge clk) if (tx.adv && tx.v2 && tx.eop2) $display("t=%0t   tx stage2 eop lb2 %0d fcs2 %08h tb %0d", $time, tx.lb2, tx.fcs2, tx.tb);
    reg [7:0] pf [0:59]; reg [31:0] c2; integer q;
    initial begin
        wait (aal); repeat (20) @(posedge clk);
        // reference FCS of the 60-byte pause frame
        for (q = 0; q < 60; q = q + 1) pf[q] = 0;
        pf[0]=8'h01; pf[1]=8'h80; pf[2]=8'hC2; pf[3]=0; pf[4]=0; pf[5]=8'h01; pf[6]=8'h02; pf[7]=8'hCA; pf[8]=8'h7A; pf[9]=0; pf[10]=0; pf[11]=8'h01;
        pf[12]=8'h88; pf[13]=8'h08; pf[14]=0; pf[15]=8'h01; pf[16]=8'hFF; pf[17]=8'hFF;
        c2 = 32'hFFFFFFFF; for (q = 0; q < 60; q = q + 1) c2 = crc_byte(c2, pf[q]);
        $display("reference FCS bytes %02h %02h %02h %02h (fcs word %08h)", ~c2[7:0], ~c2[15:8], ~c2[23:16], ~c2[31:24], ~c2);
        @(negedge clk); pzreq = 1; @(negedge clk); pzreq = 0;
        repeat (300) @(posedge clk);
        $display("rx frames %0d crc_err %0d ctrl %0d", nf, ncrc, nctrl);
        $finish;
    end
endmodule
