// Testbench for ddrtest: a behavioural Avalon-MM memory (4096 words of 576 bits, random ready, read latency 6 with
// random gaps) behind the engine, the host side driven through register tasks.
//   1. poke / peek            2. test over 1000 words, two passes: no error
//   3. a stuck data bit at one address: one failing word, mask, address and data reported
//   4. repeat mode stopped by the host    5. command before calibration is dropped
`timescale 1ns/1ps
module tb_ddrtest;
    reg cclk = 0, uclk = 0, crst_n = 0, urst_n = 0, cal = 0;
    always #2     cclk = ~cclk;      // 250 MHz
    always #1.875 uclk = ~uclk;      // 266.67 MHz

    reg  [8:0]   csr_addr = 0;
    reg          csr_read = 0, csr_write = 0;
    reg  [31:0]  csr_wdata = 0;
    wire [31:0]  csr_rdata;
    wire         csr_rvalid;
    wire         amm_read, amm_write, amm_ready;
    wire [24:0]  amm_address;
    wire [575:0] amm_writedata;
    wire [71:0]  amm_byteenable;
    integer      bi;
    integer      n_lane = 0;
    reg  [575:0] amm_readdata;
    reg          amm_readdatavalid = 0;
    wire [4:0]   stat;
    wire         running;

    ddrtest dut (
        .cclk(cclk), .crst_n(crst_n), .csr_addr(csr_addr), .csr_read(csr_read), .csr_write(csr_write),
        .csr_wdata(csr_wdata), .csr_rdata(csr_rdata), .csr_rvalid(csr_rvalid), .stat(stat), .running(running),
        .cal_success(cal), .cal_fail(1'b0), .uclk(uclk), .urst_n(urst_n),
        .amm_ready(amm_ready), .amm_read(amm_read), .amm_write(amm_write), .amm_address(amm_address),
        .amm_readdata(amm_readdata), .amm_writedata(amm_writedata), .amm_burstcount(), .amm_byteenable(amm_byteenable),
        .amm_readdatavalid(amm_readdatavalid));

    // ---------------- memory model ----------------
    reg [575:0] mem [0:4095];
    reg         rdy = 0;
    reg [24:0]  q_addr [0:63];
    integer     q_wr = 0, q_rd = 0, lat = 0;
    reg [24:0]  fault_addr = 25'h1FFFFFF;    // reads of this address return bit 77 inverted
    integer     n_wr = 0, n_rd = 0;
    assign amm_ready = rdy;
    always @(posedge uclk) begin
        rdy <= ($random & 7) != 0 && (q_wr - q_rd) < 40;
        amm_readdatavalid <= 0;
        if (amm_write && amm_ready) begin
            for (bi = 0; bi < 72; bi = bi + 1)
                if (amm_byteenable[bi]) mem[amm_address[11:0]][8*bi +: 8] = amm_writedata[8*bi +: 8];
            n_wr = n_wr + 1;
            if (amm_byteenable != {72{1'b1}}) n_lane = n_lane + 1;
        end
        if (amm_read && amm_ready) begin
            q_addr[q_wr % 64] = amm_address;
            q_wr = q_wr + 1;
            n_rd = n_rd + 1;
            if (lat == 0) lat = 6;
        end
        if (lat > 1) lat = lat - 1;
        else if (q_rd < q_wr && ($random & 3) != 0) begin
            amm_readdata <= mem[q_addr[q_rd % 64][11:0]] ^ ((q_addr[q_rd % 64] == fault_addr) ? (576'd1 << 77) : 576'd0);
            amm_readdatavalid <= 1;
            q_rd = q_rd + 1;
        end
    end

    // ---------------- host tasks ----------------
    task wr(input [11:0] off, input [31:0] v);
        begin
            @(posedge cclk); csr_addr <= off[10:2]; csr_wdata <= v; csr_write <= 1;
            @(posedge cclk); csr_write <= 0;
        end
    endtask
    reg [31:0] rv;
    task rd(input [11:0] off);
        begin
            @(posedge cclk); csr_addr <= off[10:2]; csr_read <= 1;
            @(posedge cclk); csr_read <= 0;
            @(posedge cclk); rv = csr_rdata;
        end
    endtask
    task wait_idle;
        begin
            rd(12'h008);
            while (rv[0]) rd(12'h008);
        end
    endtask

    integer k, fails = 0;
    task check(input [255:0] what, input [31:0] got, input [31:0] want);
        if (got !== want) begin
            $display("FAIL %0s: got %h want %h", what, got, want);
            fails = fails + 1;
        end
    endtask

    initial begin
        #100 crst_n = 1;
        // 5. command before calibration: dropped, not executed later
        #50 urst_n = 1;
        wr(12'h004, 32'h1);
        wait_idle;
        #200 cal = 1;
        #500;
        check("no write before calibration", n_wr, 0);
        rd(12'h000); check("id", rv, 32'hDD400001);

        // 1. poke / peek
        for (k = 0; k < 18; k = k + 1) wr(12'h040 + 4 * k, 32'hA5000000 + k);
        wr(12'h010, 25'd77);
        wr(12'h004, 32'h2); wait_idle;
        for (k = 0; k < 18; k = k + 1) wr(12'h040 + 4 * k, 32'h0);
        wr(12'h010, 25'd78);
        wr(12'h004, 32'h2); wait_idle;
        wr(12'h010, 25'd77);
        wr(12'h004, 32'h4); wait_idle;
        for (k = 0; k < 18; k = k + 1) begin rd(12'h100 + 4 * k); check("peek", rv, 32'hA5000000 + k); end

        // poke with word enables: only words 1 and 17 of word 77 change
        for (k = 0; k < 18; k = k + 1) wr(12'h040 + 4 * k, 32'h5A000000 + k);
        wr(12'h094, 32'h20002);
        wr(12'h004, 32'h2); wait_idle;
        wr(12'h094, 32'h3FFFF);
        wr(12'h004, 32'h4); wait_idle;
        for (k = 0; k < 18; k = k + 1) begin rd(12'h100 + 4 * k); check("poke with enables", rv, ((k == 1 || k == 17) ? 32'h5A000000 : 32'hA5000000) + k); end

        // random write benchmark: 500 single-lane writes inside words 2048..2303
        n_wr = 0; n_lane = 0;
        wr(12'h014, 25'd2048); wr(12'h018, 25'd255); wr(12'h090, 32'd500); wr(12'h00C, 32'h300);
        wr(12'h004, 32'h1); wait_idle;
        check("random writes", n_wr, 500); check("random writes with one lane", n_lane, 500);
        rd(12'h034); $display("random write phase %0d cycles", rv);
        wr(12'h00C, 32'h0);

        // 2. two clean passes over 1000 words
        n_wr = 0; n_rd = 0;
        wr(12'h014, 25'd100); wr(12'h018, 25'd1099); wr(12'h01C, 32'h1234);
        wr(12'h00C, 32'h0);
        wr(12'h004, 32'h1); wait_idle;
        rd(12'h024); check("passes", rv, 1);
        rd(12'h028); check("errs", rv, 0);
        check("words written", n_wr, 1000); check("words read", n_rd, 1000);
        rd(12'h034); $display("write phase %0d cycles, read phase:", rv); rd(12'h038); $display("  %0d cycles", rv);
        $display("word 100 lanes 0,1,17: %h %h %h", mem[100][31:0], mem[100][63:32], mem[100][575:544]);

        // 3. a flipped bit at address 555
        fault_addr = 25'd555;
        wr(12'h004, 32'h1); wait_idle;
        rd(12'h028); check("errs with fault", rv, 1);
        rd(12'h02C); check("erraddr", rv, 555);
        rd(12'h008); check("status error bit", rv[3], 1);
        for (k = 0; k < 18; k = k + 1) begin rd(12'h180 + 4 * k); check("errmask", rv, (k == 2) ? 32'h2000 : 32'h0); end
        rd(12'h100 + 8); check("first failing data", rv, mem[555][95:64] ^ 32'h2000);
        // read phase only, stop at the first error: the fault is found again
        wr(12'h00C, 32'h90);
        wr(12'h004, 32'h1); wait_idle;
        rd(12'h028); check("errs read-only", rv, 1);
        fault_addr = 25'h1FFFFFF;

        // modes 1 and 2
        wr(12'h020, 32'hDEADBEEF);
        wr(12'h00C, 32'h2);
        wr(12'h004, 32'h1); wait_idle;
        rd(12'h028); check("errs mode 2", rv, 0);
        check("mode 2 even", mem[100][63:32], 32'hDEADBEEF); check("mode 2 odd", mem[101][63:32], ~32'hDEADBEEF);

        // 4. repeat until stopped
        wr(12'h00C, 32'h40);
        wr(12'h004, 32'h1);
        #300000;
        rd(12'h008); check("still running", rv[1:0], 2'b11);
        wr(12'h004, 32'h8); wait_idle;
        rd(12'h024); $display("passes before stop: %0d", rv);
        if (rv < 2) begin $display("FAIL: repeat mode"); fails = fails + 1; end
        rd(12'h028); check("errs repeat", rv, 0);

        // EMIF reset while a test runs: busy clears once calibration is back, no hang
        wr(12'h004, 32'h1);
        #2000 urst_n = 0; cal = 0;
        #500 urst_n = 1;
        #200 cal = 1;
        wait_idle;
        rd(12'h03C); $display("freq count %0d", rv);
        if (fails) $display("FAILED (%0d)", fails); else $display("PASS");
        $finish;
    end
    initial #50_000_000 begin $display("FAIL: timeout"); $finish; end
endmodule
