// Lookup-table infrastructure: simple dual-port RAM (write + read, one clock, read latency 1) and the host write window.
module sdp_ram #(parameter W = 32, AW = 9) (
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [W-1:0]  wdata,
    input  wire [AW-1:0] raddr,
    output reg  [W-1:0]  q = {W{1'b0}}
);
    reg [W-1:0] mem [0:(1<<AW)-1];
    integer i;
    initial for (i = 0; i < (1 << AW); i = i + 1) mem[i] = {W{1'b0}};
    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
`ifdef RWCHECK
        q <= (we && waddr == raddr) ? {W{1'bx}} : mem[raddr];   // a same-address read-during-write is undefined in the RAM block: make it visible
`else
        q <= mem[raddr];
`endif
    end
endmodule

// the same with a read enable: the output register moves only with re (for pipelines whose stages move with an enable:
// a read that keeps following the address would hand the next stage the key of the block behind after a stall)
module sdp_ram_re #(parameter W = 32, AW = 9) (
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [W-1:0]  wdata,
    input  wire          re,
    input  wire [AW-1:0] raddr,
    output reg  [W-1:0]  q = {W{1'b0}}
);
    reg [W-1:0] mem [0:(1<<AW)-1];
    integer i;
    initial for (i = 0; i < (1 << AW); i = i + 1) mem[i] = {W{1'b0}};
    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
`ifdef RWCHECK
        if (re) q <= (we && waddr == raddr) ? {W{1'bx}} : mem[raddr];
`else
        if (re) q <= mem[raddr];
`endif
    end
endmodule

// Host table writes arrive as PIO values {tw_addr: [31:28] table, [15:0] index}, tw_d0..3 (128 bits) and a toggle on tw_go[0].
// This block moves the toggle into the table clock domain and issues one write pulse (the data registers are stable by then).
module tbl_writer (
    input  wire         clk,
    input  wire [31:0]  tw_addr,
    input  wire [127:0] tw_data,
    input  wire         tw_go,
    output reg          we = 1'b0,
    output reg  [3:0]   sel = 4'd0,
    output reg  [15:0]  addr = 16'd0,
    output reg  [127:0] data = 128'd0
);
    reg [3:0] sync_go = 4'd0;
    always @(posedge clk) begin
        sync_go <= {sync_go[2:0], tw_go};
        we <= sync_go[2] ^ sync_go[3];
        sel <= tw_addr[31:28]; addr <= tw_addr[15:0]; data <= tw_data;
    end
endmodule
