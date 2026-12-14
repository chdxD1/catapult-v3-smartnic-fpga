// =====================================================================================================================
// ddrtest.v - memory tester and host access port for one DDR4 channel
//
// Sits between the host's register window (PCIe core clock) and the Avalon-MM port of the Arria 10 hard memory
// controller (EMIF user clock, a quarter of the memory clock). One Avalon word is one memory burst: 8 transfers of
// all 72 data lines = 576 bits, so the 2^25 words of a channel are 2.25 GiB.
//
//   host registers (cclk) --request toggle--> engine (uclk) --> amm_* --> hard controller --> DDR4
//                         <---ack toggle-----    |  compare pipeline <-- amm_readdata
//                         <---results (quasi-static, read when not busy)
//
// The engine runs one command at a time:
//   test  - per pass: write every word from START to END with a pattern, read them all back and compare. Counts the
//           words that differ, collects the differing bits in a 576-bit mask and keeps address and data of the first
//           failing word. Both phases issue one request per clock as long as the controller is ready.
//   poke  - write the 576-bit write buffer to word ADDR; BE selects which of its 18 32-bit words are written
//   random write benchmark (CFG[8], a variant of test) - COUNT writes to pseudo-random words START + (random & END),
//           no read phase; WCYC then gives the rate. With CFG[9] each write carries one 32-bit word (byte enables
//           of one lane, rotating), which is what a pixel write looks like.
//   peek  - read word ADDR into the read buffer
//
// The host side never waits for the memory side: a register read is answered from cclk registers or from uclk
// registers that stand still while the engine is idle. A dead user clock (EMIF in reset, calibration failed) shows
// as "busy" or as a zero clock frequency, never as a hung bus. Commands given before calibration are dropped.
//
// Pattern of a word (mode 0): 18 words of 32 bits, word w = xorshift32(rotl(address, w) ^ LANE[w] ^ seed), with
// seed = SEED + pass number. An address fault therefore reads back the data of another address and is found; over a
// few passes every bit of every word sees both values. Modes 1 and 2 write PATTERN in every 32-bit word, mode 2
// inverted in odd words.
//
// Bit i of a 576-bit word is data line i % 72 in transfer i / 72 of the burst.
//
// Registers (byte offset, 32 bit):
//   0x000 ID       ro  0xDD400001
//   0x004 CMD      wo  [0] start test, [1] poke, [2] peek (one of them; ignored while busy), [3] stop the test (level)
//   0x008 STATUS   ro  [0] busy, [1] test running, [2] read phase, [3] an error was seen, [4] calibration ok,
//                      [5] calibration failed, [6] user reset released, [7] user clock alive
//   0x00C CFG      rw  [1:0] mode: 0 hash, 1 PATTERN, 2 PATTERN / ~PATTERN alternating by address,
//                      [4] skip the write phase, [5] skip the read phase, [6] repeat passes until stopped,
//                      [7] stop at the first failing word, [8] random write benchmark, [9] with [8]: one lane per write
//   0x010 ADDR     rw  word address for poke and peek (25 bits)
//   0x014 START    rw  first word of the test
//   0x018 END      rw  last word of the test (reset: 0x1FFFFFF)
//   0x01C SEED     rw  pattern seed of the first pass
//   0x020 PATTERN  rw  data word of modes 1 and 2
//   0x024 PASSES   ro  completed passes
//   0x028 ERRS     ro  words that differed (stops at 0xFFFFFFFF)
//   0x02C ERRADDR  ro  address of the first failing word
//   0x030 CUR      ro  progress: next address to write / to check (changes while running, read twice)
//   0x034 WCYC     ro  user clock cycles spent in write phases
//   0x038 RCYC     ro  user clock cycles spent in read phases
//   0x03C FREQ     ro  user clock frequency: edges of uclk / 512 counted over 2^24 cclk cycles
//   0x040 WBUF     rw  18 words: write buffer for poke
//   0x090 COUNT    rw  number of writes of the random write benchmark
//   0x094 BE       rw  [17:0] 32-bit words of the write buffer that poke writes (reset: all)
//   0x100 RBUF     ro  18 words: data of the last peek, or of the first failing word of a test
//   0x180 ERRMASK  ro  18 words: every bit that differed in any word of the test
// The ro registers from PASSES to CUR, RBUF and ERRMASK belong to the engine: they are stable while busy is 0.
// =====================================================================================================================
module ddrtest (
    // host registers, PCIe core clock
    input  wire         cclk,
    input  wire         crst_n,
    input  wire [8:0]   csr_addr,           // register number (byte offset / 4)
    input  wire         csr_read,
    input  wire         csr_write,
    input  wire [31:0]  csr_wdata,
    output reg  [31:0]  csr_rdata,          // valid with csr_rvalid, the clock after csr_read
    output reg          csr_rvalid,
    output wire [4:0]   stat,               // in cclk: [0] cal ok, [1] cal failed, [3] user reset released, [4] uclk alive
    output wire         running,            // in cclk: a test is running
    // EMIF status (asynchronous)
    input  wire         cal_success,
    input  wire         cal_fail,
    // EMIF user clock domain: Avalon-MM master to the hard controller
    input  wire         uclk,
    input  wire         urst_n,             // asynchronous assertion, released in uclk
    input  wire         amm_ready,
    output reg          amm_read,
    output reg          amm_write,
    output reg  [24:0]  amm_address,        // word address
    input  wire [575:0] amm_readdata,
    output reg  [575:0] amm_writedata,
    output wire [6:0]   amm_burstcount,     // always 1
    output wire [71:0]  amm_byteenable,     // per 32-bit word: all four bytes or none
    input  wire         amm_readdatavalid
);
    localparam NW = 18;                      // 32-bit words in a 576-bit memory word

    // -----------------------------------------------------------------------------------------------------------------
    // pattern generator (pure function of address, seed and mode; used for writing and for checking)
    // -----------------------------------------------------------------------------------------------------------------
    function [31:0] xorshift32(input [31:0] x);
        reg [31:0] a, b;
        begin
            a = x ^ (x << 13);
            b = a ^ (a >> 17);
            xorshift32 = b ^ (b << 5);
        end
    endfunction

    function [31:0] rotl32(input [31:0] x, input integer n);
        rotl32 = (n == 0) ? x : ((x << n) | (x >> (32 - n)));
    endfunction

    // lane constants: xorshift32 applied w + 1 times to 0x9E3779B9
    function [31:0] lane_const(input integer w);
        integer k;
        reg [31:0] v;
        begin
            v = 32'h9E3779B9;
            for (k = 0; k <= w; k = k + 1)
                v = xorshift32(v);
            lane_const = v;
        end
    endfunction

    function [575:0] pattern(input [24:0] addr, input [31:0] seed, input [1:0] mode, input [31:0] fixed);
        integer w;
        begin
            for (w = 0; w < NW; w = w + 1)
                if (mode == 2'd0)
                    pattern[32*w +: 32] = xorshift32(rotl32({7'd0, addr}, w) ^ lane_const(w) ^ seed);
                else
                    pattern[32*w +: 32] = fixed ^ {32{mode[1] & addr[0]}};
        end
    endfunction

    // -----------------------------------------------------------------------------------------------------------------
    // host side (cclk): registers, request toggle, status synchronizers, user clock frequency meter
    // -----------------------------------------------------------------------------------------------------------------
    reg  [31:0] c_wbuf [0:NW-1];
    reg  [24:0] c_addr    = 25'd0;
    reg  [24:0] c_start   = 25'd0;
    reg  [24:0] c_end     = 25'h1FFFFFF;
    reg  [31:0] c_seed    = 32'd0;
    reg  [31:0] c_pattern = 32'd0;
    reg  [9:0]  c_cfg     = 10'd0;
    reg  [31:0] c_count   = 32'd0;
    reg  [NW-1:0] c_be    = {NW{1'b1}};
    reg  [2:0]  c_op      = 3'd0;           // command of the pending request: [0] test, [1] poke, [2] peek
    reg         c_req     = 1'b0;           // toggles per command
    reg         c_stop    = 1'b0;

    // engine results (uclk registers, declared here because the read multiplexer uses them)
    reg         u_ack     = 1'b0;           // follows c_req when the command is done
    reg         r_running = 1'b0;
    reg         r_phase   = 1'b0;
    reg         r_err     = 1'b0;
    reg  [31:0] r_passes  = 32'd0;
    reg  [31:0] r_errs    = 32'd0;
    reg  [24:0] r_erraddr = 25'd0;
    reg  [25:0] r_cur     = 26'd0;
    reg  [31:0] r_wcyc    = 32'd0;
    reg  [31:0] r_rcyc    = 32'd0;
    reg  [575:0] r_rbuf;
    reg  [575:0] r_errmask;
    reg  [9:0]  u_div     = 10'd0;          // free-running divider for the frequency meter

    // synchronizers into cclk
    reg  [2:0]  sync_ack  = 3'd0;
    reg  [1:0]  sync_run  = 2'd0;
    reg  [1:0]  sync_ph   = 2'd0;
    reg  [1:0]  sync_err  = 2'd0;
    reg  [1:0]  sync_cok  = 2'd0;
    reg  [1:0]  sync_cfl  = 2'd0;
    reg  [1:0]  sync_urs  = 2'd0;
    reg  [2:0]  sync_div  = 3'd0;
    always @(posedge cclk) begin
        sync_ack <= {sync_ack[1:0], u_ack};
        sync_run <= {sync_run[0], r_running};
        sync_ph  <= {sync_ph[0], r_phase};
        sync_err <= {sync_err[0], r_err};
        sync_cok <= {sync_cok[0], cal_success};
        sync_cfl <= {sync_cfl[0], cal_fail};
        sync_urs <= {sync_urs[0], urst_n};
        sync_div <= {sync_div[1:0], u_div[9]};
    end
    wire busy = c_req ^ sync_ack[2];

    // frequency meter: edges of uclk / 512 in a window of 2^24 cclk cycles
    reg  [23:0] c_win   = 24'd0;
    reg  [23:0] c_edges = 24'd0;
    reg  [23:0] c_freq  = 24'd0;
    reg         c_alive = 1'b0;
    always @(posedge cclk) begin
        c_win <= c_win + 24'd1;
        if (&c_win) begin
            c_freq  <= c_edges;
            c_alive <= (c_edges != 24'd0);
            c_edges <= 24'd0;
        end else if (sync_div[2] ^ sync_div[1])
            c_edges <= c_edges + 24'd1;
    end

    assign stat    = {c_alive, sync_urs[1], 1'b0, sync_cfl[1], sync_cok[1]};
    assign running = sync_run[1];
    wire [31:0] status = {24'd0, c_alive, sync_urs[1], sync_cfl[1], sync_cok[1], sync_err[1], sync_ph[1], sync_run[1], busy};

    // register writes
    integer i;
    initial for (i = 0; i < NW; i = i + 1) c_wbuf[i] = 32'd0;
    always @(posedge cclk or negedge crst_n) begin
        if (!crst_n) begin
            c_addr    <= 25'd0;
            c_start   <= 25'd0;
            c_end     <= 25'h1FFFFFF;
            c_seed    <= 32'd0;
            c_pattern <= 32'd0;
            c_cfg     <= 10'd0;
            c_count   <= 32'd0;
            c_be      <= {NW{1'b1}};
            c_stop    <= 1'b0;
        end else if (csr_write) begin
            case (csr_addr)
                9'h001: c_stop    <= csr_wdata[3];
                9'h003: c_cfg     <= csr_wdata[9:0];
                9'h004: c_addr    <= csr_wdata[24:0];
                9'h005: c_start   <= csr_wdata[24:0];
                9'h006: c_end     <= csr_wdata[24:0];
                9'h007: c_seed    <= csr_wdata;
                9'h008: c_pattern <= csr_wdata;
                9'h024: c_count   <= csr_wdata;
                9'h025: c_be      <= csr_wdata[NW-1:0];
                default: ;
            endcase
        end
    end
    // the request toggle and its command survive a PCIe reset: the engine may still be working on it
    always @(posedge cclk) begin
        if (csr_write && csr_addr == 9'h001 && !busy && csr_wdata[2:0] != 3'd0) begin
            c_op  <= csr_wdata[2:0];
            c_req <= ~c_req;
        end
        if (csr_write && csr_addr >= 9'h010 && csr_addr < 9'h010 + NW)
            c_wbuf[csr_addr - 9'h010] <= csr_wdata;
    end

    // register reads
    wire [4:0] ridx = csr_addr[4:0];
    always @(posedge cclk) begin
        csr_rvalid <= csr_read;
        csr_rdata  <= 32'd0;
        if (csr_addr < 9'h010) begin
            case (csr_addr[3:0])
                4'h0: csr_rdata <= 32'hDD400001;
                4'h2: csr_rdata <= status;
                4'h3: csr_rdata <= {22'd0, c_cfg};
                4'h4: csr_rdata <= {7'd0, c_addr};
                4'h5: csr_rdata <= {7'd0, c_start};
                4'h6: csr_rdata <= {7'd0, c_end};
                4'h7: csr_rdata <= c_seed;
                4'h8: csr_rdata <= c_pattern;
                4'h9: csr_rdata <= r_passes;
                4'hA: csr_rdata <= r_errs;
                4'hB: csr_rdata <= {7'd0, r_erraddr};
                4'hC: csr_rdata <= {6'd0, r_cur};
                4'hD: csr_rdata <= r_wcyc;
                4'hE: csr_rdata <= r_rcyc;
                4'hF: csr_rdata <= {8'd0, c_freq};
                default: ;
            endcase
        end else if (csr_addr < 9'h010 + NW)
            csr_rdata <= c_wbuf[csr_addr - 9'h010];
        else if (csr_addr == 9'h024)
            csr_rdata <= c_count;
        else if (csr_addr == 9'h025)
            csr_rdata <= {{(32-NW){1'b0}}, c_be};
        else if (csr_addr[8:5] == 4'h2 && ridx < NW)        // 0x100
            csr_rdata <= r_rbuf[32*ridx +: 32];
        else if (csr_addr[8:5] == 4'h3 && ridx < NW)        // 0x180
            csr_rdata <= r_errmask[32*ridx +: 32];
    end

    // the write buffer as one vector for the engine
    wire [575:0] wbuf;
    genvar g;
    generate for (g = 0; g < NW; g = g + 1) begin : g_wbuf
        assign wbuf[32*g +: 32] = c_wbuf[g];
    end endgenerate

    // -----------------------------------------------------------------------------------------------------------------
    // engine (uclk)
    // -----------------------------------------------------------------------------------------------------------------
    assign amm_burstcount = 7'd1;
    reg  [NW-1:0] be_lane = {NW{1'b1}};      // 32-bit words of the current write that are enabled
    generate for (g = 0; g < NW; g = g + 1) begin : g_be
        assign amm_byteenable[4*g +: 4] = {4{be_lane[g]}};
    end endgenerate

    always @(posedge uclk) u_div <= u_div + 10'd1;

    // synchronizers into uclk; commands are accepted after calibration and a few clocks of settling
    reg  [2:0]  sync_req  = 3'd0;
    reg  [1:0]  sync_stop = 2'd0;
    reg  [1:0]  sync_ucal = 2'd0;
    reg  [3:0]  u_boot    = 4'd0;
    always @(posedge uclk or negedge urst_n) begin
        if (!urst_n) begin
            sync_req  <= 3'd0;
            sync_stop <= 2'd0;
            sync_ucal <= 2'd0;
            u_boot    <= 4'd0;
        end else begin
            sync_req  <= {sync_req[1:0], c_req};
            sync_stop <= {sync_stop[0], c_stop};
            sync_ucal <= {sync_ucal[0], cal_success};
            if (!sync_ucal[1])
                u_boot <= 4'd0;
            else if (!(&u_boot))
                u_boot <= u_boot + 4'd1;
        end
    end
    wire u_req   = sync_req[2];
    wire u_ready = &u_boot;

    // configuration in use: copied from the host registers when a command starts (they stand still then)
    wire [1:0]  mode    = c_cfg[1:0];
    wire        skip_wr = c_cfg[4];
    wire        skip_rd = c_cfg[5];
    wire        repeat_passes = c_cfg[6];
    wire        stop_on_error = c_cfg[7];
    wire        random_wr     = c_cfg[8];
    wire        random_lane   = c_cfg[9];
    wire        stop_now = sync_stop[1] | (stop_on_error & r_err);

    localparam [3:0] S_IDLE  = 4'd0,     // wait for a command
                     S_POKE  = 4'd1,     // single write: wait for ready
                     S_PEEK  = 4'd2,     // single read: wait for ready
                     S_PEEKW = 4'd3,     // single read: wait for the data
                     S_PASS  = 4'd4,     // set up a pass
                     S_WR    = 4'd5,     // write phase
                     S_RD    = 4'd6,     // read phase: issue the reads
                     S_RDW   = 4'd7,     // read phase: wait for the outstanding data
                     S_FLUSH = 4'd8,     // let the compare pipeline finish
                     S_NEXT  = 4'd9,     // end of a pass
                     S_DONE  = 4'd10;    // acknowledge
    reg  [3:0]  state   = S_IDLE;
    reg  [31:0] seed    = 32'd0;         // seed of the current pass
    reg  [24:0] wa      = 25'd0;         // next address to write
    reg         w_more  = 1'b0;          // wa is still inside the range
    reg  [24:0] ra      = 25'd0;         // next address to read
    reg         r_more  = 1'b0;
    reg  [24:0] ca      = 25'd0;         // address of the next word that comes back
    reg  [25:0] issued  = 26'd0;         // reads issued in this pass
    reg  [25:0] returned = 26'd0;        // read words received in this pass
    reg         peek_got = 1'b0;
    reg  [2:0]  flush   = 3'd0;
    reg         checking = 1'b0;         // read data belongs to the test
    reg  [31:0] rnd     = 32'd1;         // random write benchmark: xorshift32 state, address = START + (rnd & END)
    reg  [31:0] wcnt    = 32'd0;         // random write benchmark: writes left after the current one
    reg  [NW-1:0] lane  = {{(NW-1){1'b0}}, 1'b1};   // rotating lane of the random write benchmark
    wire [24:0] rnd_addr = c_start + (rnd[24:0] & c_end);

    // compare pipeline registers
    reg         v0 = 1'b0, v1 = 1'b0, v2 = 1'b0;
    reg  [575:0] d0, d1, d2;             // read data
    reg  [575:0] e0;                     // expected data
    reg  [575:0] x1, x2;                 // difference
    reg  [24:0] a0, a1, a2;              // address
    reg  [NW-1:0] nz2;                   // difference per 32-bit word is not zero
    wire        take = amm_readdatavalid & checking;
    reg         peek_v = 1'b0;           // d0 holds the data of a single read

    always @(posedge uclk or negedge urst_n) begin
        if (!urst_n) begin
            state     <= S_IDLE;
            u_ack     <= 1'b0;
            amm_read  <= 1'b0;
            amm_write <= 1'b0;
            r_running <= 1'b0;
            r_phase   <= 1'b0;
            checking  <= 1'b0;
            peek_got  <= 1'b0;
        end else begin
            case (state)
                S_IDLE: begin
                    r_running <= 1'b0;
                    r_phase   <= 1'b0;
                    checking  <= 1'b0;
                    peek_got  <= 1'b0;
                    if (!u_ready)
                        u_ack <= u_req;                  // not calibrated: drop the command
                    else if (u_req != u_ack) begin
                        if (c_op[0]) begin
                            r_running <= 1'b1;
                            state     <= S_PASS;
                        end else if (c_op[1]) begin
                            amm_write <= 1'b1;
                            state     <= S_POKE;
                        end else if (c_op[2]) begin
                            amm_read  <= 1'b1;
                            state     <= S_PEEK;
                        end else
                            state     <= S_DONE;
                    end
                end
                S_POKE: begin
                    if (amm_ready) begin
                        amm_write <= 1'b0;
                        state     <= S_DONE;
                    end
                end
                S_PEEK: begin
                    if (amm_readdatavalid)
                        peek_got <= 1'b1;
                    if (amm_ready) begin
                        amm_read <= 1'b0;
                        state    <= S_PEEKW;
                    end
                end
                S_PEEKW: begin
                    if (amm_readdatavalid || peek_got)
                        state <= S_DONE;
                end
                S_PASS: begin
                    r_phase <= 1'b0;
                    if (stop_now)
                        state <= S_DONE;
                    else if (!skip_wr || random_wr)
                        state <= S_WR;
                    else if (!skip_rd) begin
                        r_phase  <= 1'b1;
                        checking <= 1'b1;
                        state    <= S_RD;
                    end else
                        state <= S_NEXT;
                end
                S_WR: begin
                    if (!amm_write || amm_ready) begin
                        if (!w_more || stop_now) begin
                            amm_write <= 1'b0;
                            if (stop_now)
                                state <= S_DONE;
                            else if (skip_rd || random_wr)
                                state <= S_NEXT;
                            else begin
                                r_phase  <= 1'b1;
                                checking <= 1'b1;
                                state    <= S_RD;
                            end
                        end else
                            amm_write <= 1'b1;
                    end
                end
                S_RD: begin
                    if (!amm_read || amm_ready) begin
                        if (!r_more || stop_now) begin
                            amm_read <= 1'b0;
                            state    <= S_RDW;
                        end else
                            amm_read <= 1'b1;
                    end
                end
                S_RDW: begin
                    if (issued == returned)
                        state <= S_FLUSH;
                end
                S_FLUSH: begin
                    if (&flush) begin
                        checking <= 1'b0;
                        state    <= S_NEXT;
                    end
                end
                S_NEXT: begin
                    if (repeat_passes && !random_wr && !stop_now)
                        state <= S_PASS;
                    else
                        state <= S_DONE;
                end
                S_DONE: begin
                    u_ack <= u_req;
                    state <= S_IDLE;
                end
                default: state <= S_IDLE;
            endcase
        end
    end

    // address counters, write data, pass bookkeeping (no reset: set up by the states before they are used)
    wire wr_step = (state == S_WR) && (!amm_write || amm_ready) && w_more && !stop_now;
    wire rd_step = (state == S_RD) && (!amm_read  || amm_ready) && r_more && !stop_now;
    always @(posedge uclk) begin
        flush <= (state == S_FLUSH) ? flush + 3'd1 : 3'd0;

        // a new test starts with clean results
        if (state == S_IDLE && u_ready && u_req != u_ack && c_op[0]) begin
            seed     <= c_seed;
            r_passes <= 32'd0;
            r_wcyc   <= 32'd0;
            r_rcyc   <= 32'd0;
        end
        if (state == S_IDLE && u_ready && u_req != u_ack && c_op[1]) begin
            amm_address   <= c_addr;
            amm_writedata <= wbuf;
            be_lane       <= c_be;
        end
        if (state == S_IDLE && u_ready && u_req != u_ack && c_op[2])
            amm_address   <= c_addr;

        if (state == S_PASS) begin
            wa       <= c_start;
            w_more   <= !random_wr || (c_count != 32'd0);
            wcnt     <= c_count - 32'd1;
            rnd      <= c_seed | 32'd1;
            lane     <= {{(NW-1){1'b0}}, 1'b1};
            be_lane  <= {NW{1'b1}};
            ra       <= c_start;
            r_more   <= 1'b1;
            ca       <= c_start;
            issued   <= 26'd0;
            returned <= 26'd0;
        end
        if (wr_step && !random_wr) begin
            amm_address   <= wa;
            amm_writedata <= pattern(wa, seed, mode, c_pattern);
            w_more        <= (wa != c_end);
            wa            <= wa + 25'd1;
        end
        if (wr_step && random_wr) begin
            amm_address   <= rnd_addr;
            amm_writedata <= {NW{rnd}};
            be_lane       <= random_lane ? lane : {NW{1'b1}};
            lane          <= {lane[NW-2:0], lane[NW-1]};
            rnd           <= xorshift32(rnd);
            w_more        <= (wcnt != 32'd0);
            wcnt          <= wcnt - 32'd1;
            wa            <= wa + 25'd1;
        end
        if (rd_step) begin
            amm_address <= ra;
            r_more      <= (ra != c_end);
            ra          <= ra + 25'd1;
            issued      <= issued + 26'd1;
        end
        if (take) begin
            ca       <= ca + 25'd1;
            returned <= returned + 26'd1;
        end
        if (state == S_WR)
            r_wcyc <= r_wcyc + 32'd1;
        if (state == S_RD || state == S_RDW)
            r_rcyc <= r_rcyc + 32'd1;
        if (state == S_NEXT && !stop_now) begin
            r_passes <= r_passes + 32'd1;
            seed     <= seed + 32'd1;
        end
        r_cur <= r_phase ? {1'b0, ca} : {1'b0, wa};
    end

    // -----------------------------------------------------------------------------------------------------------------
    // compare pipeline
    //   0: read data and the expected data of its address   1: difference   2: difference per 32-bit word non-zero
    //   3: count, collect the mask, keep the first failing word
    // -----------------------------------------------------------------------------------------------------------------
    integer w;
    wire start_test = (state == S_IDLE) && u_ready && (u_req != u_ack) && c_op[0];
    always @(posedge uclk) begin
        v0 <= take;
        d0 <= amm_readdata;
        e0 <= pattern(ca, seed, mode, c_pattern);
        a0 <= ca;

        v1 <= v0;
        d1 <= d0;
        x1 <= d0 ^ e0;
        a1 <= a0;

        v2 <= v1;
        d2 <= d1;
        x2 <= x1;
        a2 <= a1;
        for (w = 0; w < NW; w = w + 1)
            nz2[w] <= |x1[32*w +: 32];

        if (start_test) begin
            r_err     <= 1'b0;
            r_errs    <= 32'd0;
            r_errmask <= 576'd0;
        end else if (v2 && |nz2) begin
            r_err     <= 1'b1;
            r_errmask <= r_errmask | x2;
            if (~&r_errs)
                r_errs <= r_errs + 32'd1;
            if (!r_err) begin
                r_erraddr <= a2;
                r_rbuf    <= d2;
            end
        end
        // single read: taken from stage 0, so that the controller's read data has one register to reach
        peek_v <= (state == S_PEEK || state == S_PEEKW) && amm_readdatavalid;
        if (peek_v)
            r_rbuf <= d0;
    end
endmodule
