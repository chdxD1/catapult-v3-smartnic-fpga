`timescale 1ns/1ps
// vlan_proc alone: random frames (tagged with VIDs 0..7 or untagged), a table with one action per VID, software
// reference of the expected output bytes, byte-exact comparison incl. sop/eop/lb and err.
module tb_vlan;
    reg clk = 0; always #2.5 clk = ~clk;
    reg iv = 0, isop = 0, ieop = 0, ierr = 0; reg [5:0] ilb = 32; reg [255:0] id = 0;
    wire [11:0] t_addr; reg [31:0] t_q = 0;
    reg [31:0] table_mem [0:4095];
    always @(posedge clk) t_q <= table_mem[t_addr];
    wire ov, osop, oeop, oerr; wire [5:0] olb; wire [255:0] od; wire [31:0] np, ndr, nsw, npu, npo;
    vlan_proc dut (.clk(clk), .clr(1'b0), .bypass(1'b0), .iv(iv), .isop(isop), .ieop(ieop), .ierr(ierr), .ilb(ilb), .id(id), .t_addr(t_addr), .t_q(t_q),
                   .ov(ov), .osop(osop), .oeop(oeop), .oerr(oerr), .olb(olb), .od(od), .n_pass(np), .n_drop(ndr), .n_swap(nsw), .n_push(npu), .n_pop(npo));
    // expected byte stream: bytes, then 8'hEE marker, then err byte
    reg [7:0] expq [0:(1<<22)-1]; integer eq_w = 0, eq_r = 0;
    reg [7:0] fb [0:2047]; reg [7:0] ob [0:2047];
    integer i, L, OL, vid, act, tagged_f, nsent = 0, nexp = 0;
    integer flen [0:4095]; integer ftv [0:4095]; integer fact [0:4095]; integer fgap [0:4095]; integer nfe = 0;
    task send_frame; input integer len; input integer tag_vid; input integer err; integer pos, m, olen;
        begin
            // build frame
            for (m = 0; m < len; m = m + 1) fb[m] = (m * 13 + len) & 8'hFF;
            if (tag_vid >= 0) begin fb[12] = 8'h81; fb[13] = 8'h00; fb[14] = (5 << 5) | ((tag_vid >> 8) & 15); fb[15] = tag_vid & 255; end
            else begin fb[12] = 8'h08; fb[13] = 8'h00; end
            vid = (tag_vid >= 0) ? tag_vid : 0; act = table_mem[vid][3:0];
            // expected output
            olen = len;
            case (act)
                1: olen = 0;
                2: begin for (m = 0; m < len; m = m + 1) ob[m] = fb[m]; if (tag_vid >= 0) begin ob[14] = (table_mem[vid][18:16] << 5) | table_mem[vid][15:12]; ob[15] = table_mem[vid][11:4]; end end
                3: begin for (m = 0; m < 12; m = m + 1) ob[m] = fb[m]; ob[12] = 8'h81; ob[13] = 8'h00; ob[14] = (table_mem[vid][18:16] << 5) | table_mem[vid][15:12]; ob[15] = table_mem[vid][11:4];
                         for (m = 12; m < len; m = m + 1) ob[m + 4] = fb[m]; olen = len + 4; end
                4: begin if (tag_vid >= 0) begin for (m = 0; m < 12; m = m + 1) ob[m] = fb[m]; for (m = 16; m < len; m = m + 1) ob[m - 4] = fb[m]; olen = len - 4; end
                         else for (m = 0; m < len; m = m + 1) ob[m] = fb[m]; end
                default: for (m = 0; m < len; m = m + 1) ob[m] = fb[m];
            endcase
            flen[nfe] = len; ftv[nfe] = tag_vid; fact[nfe] = act; if (olen > 0) nfe = nfe + 1;
            if (olen > 0) begin for (m = 0; m < olen; m = m + 1) begin expq[eq_w] = ob[m]; eq_w = eq_w + 1; end expq[eq_w] = 8'hEE; eq_w = eq_w + 1; expq[eq_w] = err; eq_w = eq_w + 1; nexp = nexp + 1; end
            // drive words
            pos = 0;
            while (pos < len) begin
                @(negedge clk); iv = 1; isop = (pos == 0); ieop = (len - pos <= 32); ilb = ieop ? len - pos : 32; ierr = err;
                for (m = 0; m < 32; m = m + 1) id[8*m +: 8] = (pos + m < len) ? fb[pos + m] : 8'h00;
                @(posedge clk); pos = pos + 32;
            end
            @(negedge clk); iv = 0;
            nsent = nsent + 1;
        end
    endtask
    integer nrecv = 0, nerr = 0, k2, inf = 0;
    always @(posedge clk) if (ov) begin
        if (osop && inf) begin nerr = nerr + 1; $display("t=%0t sop inside frame", $time); end
        if (!osop && !inf) begin nerr = nerr + 1; $display("t=%0t word outside frame", $time); end
        inf = !oeop;
        for (k2 = 0; k2 < 32; k2 = k2 + 1) if (!oeop || k2 < olb) begin
            if (od[8*k2 +: 8] !== expq[eq_r]) begin nerr = nerr + 1; if (nerr < 6) $display("t=%0t byte %0d: got %h exp %h (frame %0d len %0d tag %0d act %0d; prev len %0d tag %0d act %0d gap %0d)", $time, eq_r, od[8*k2 +: 8], expq[eq_r], nrecv, flen[nrecv], ftv[nrecv], fact[nrecv], flen[nrecv-1], ftv[nrecv-1], fact[nrecv-1], fgap[nrecv]); end
            eq_r = eq_r + 1;
        end
        if (oeop) begin
            if (expq[eq_r] !== 8'hEE) begin nerr = nerr + 1; if (nerr < 6) $display("t=%0t length mismatch (frame %0d len %0d tag %0d act %0d lb %0d; prev len %0d act %0d)", $time, nrecv, flen[nrecv], ftv[nrecv], fact[nrecv], olb, flen[nrecv-1], fact[nrecv-1]); end
            eq_r = eq_r + 1;
            if (oerr !== expq[eq_r][0]) begin nerr = nerr + 1; $display("err flag mismatch"); end
            eq_r = eq_r + 1; nrecv = nrecv + 1;
        end
    end
    integer t, len, tv, gap;
    initial begin
        for (i = 0; i < 4096; i = i + 1) table_mem[i] = 0;
        table_mem[0] = 32'h0000_0003 | (12'd100 << 4) | (3'd2 << 16);   // untagged: push vid 100 pcp 2
        table_mem[1] = 32'h0000_0001;                                   // vid 1: drop
        table_mem[2] = 32'h0000_0002 | (12'd202 << 4) | (3'd5 << 16);   // vid 2: swap to 202 pcp 5
        table_mem[3] = 32'h0000_0004;                                   // vid 3: pop
        table_mem[4] = 32'h0000_0000;                                   // vid 4: pass
        table_mem[5] = 32'h0000_0003 | (12'd4000 << 4) | (3'd7 << 16);  // vid 5: push 4000 (double tag)
        repeat (5) @(posedge clk);
        for (t = 0; t < 1500; t = t + 1) begin
            len = 60 + (($random & 32'h7fffffff) % 1455); tv = ($random & 7) - 1;   // -1 = untagged
            gap = $random & 3; fgap[nfe] = gap; send_frame(len, tv, (($random & 31) == 0));
            repeat (gap) @(posedge clk);
        end
        repeat (50) @(posedge clk);
        $display("sent %0d expected %0d received %0d errors %0d | pass %0d drop %0d swap %0d push %0d pop %0d", nsent, nexp, nrecv, nerr, np, ndr, nsw, npu, npo);
        if (nerr == 0 && nrecv == nexp) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
