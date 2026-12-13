// ====================================================================================================================
// tables.v - lookup-table infrastructure shared by the whole design
//
//   sdp_ram     simple dual-port RAM: one write port, one read port, one clock, read latency 1 cycle
//   sdp_ram_re  the same with a read enable (the output register only moves when re is high)
//   tbl_writer  host write window: moves a PIO table write into the table's clock domain as one write pulse
//
// Every lookup table of the design (fwd.v, edit.v, repl.v, gcm.v, aes.v) is built from these. The host fills the
// tables through five PIO registers (tw_addr, tw_d0..3, tw_go); the per-clock-domain tbl_writer instances in bitw.v
// turn every toggle of tw_go[0] into a single-cycle write strobe with the table number, index and 128-bit data.
//
// RAM conventions: the RAM content is zero after configuration (initial loop; the block RAM is initialised by the
// bitstream). Reading the address that is being written in the same cycle is undefined in the hardware RAM block;
// with -DRWCHECK (sim/run.sh) such a read returns X so that a testbench notices it.
// ====================================================================================================================

// --------------------------------------------------------------------------------------------------------------------
// sdp_ram: simple dual-port RAM, W bits wide, 2^AW entries, registered read data (latency 1).
// --------------------------------------------------------------------------------------------------------------------
module sdp_ram #(parameter W = 32, AW = 9) (
    input  wire          clk,
    input  wire          we,                    // write strobe
    input  wire [AW-1:0] waddr,                 // write address
    input  wire [W-1:0]  wdata,                 // write data
    input  wire [AW-1:0] raddr,                 // read address; q follows it one cycle later
    output reg  [W-1:0]  q = {W{1'b0}}          // read data
);
    reg [W-1:0] mem [0:(1<<AW)-1];
    integer i;
    initial for (i = 0; i < (1 << AW); i = i + 1) mem[i] = {W{1'b0}};

    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
`ifdef RWCHECK
        // a same-address read-during-write is undefined in the RAM block: make it visible in simulation
        q <= (we && waddr == raddr) ? {W{1'bx}} : mem[raddr];
`else
        q <= mem[raddr];
`endif
    end
endmodule

// --------------------------------------------------------------------------------------------------------------------
// sdp_ram_re: sdp_ram with a read enable. The output register moves only while re is high.
//
// Used by pipelines whose stages advance with a common enable (the AES round-key RAMs in aes.v): a read that kept
// following the address would hand the next stage the key of the block *behind* after a stall, because the address
// has already moved on while the data stage has not.
// --------------------------------------------------------------------------------------------------------------------
module sdp_ram_re #(parameter W = 32, AW = 9) (
    input  wire          clk,
    input  wire          we,                    // write strobe
    input  wire [AW-1:0] waddr,                 // write address
    input  wire [W-1:0]  wdata,                 // write data
    input  wire          re,                    // read enable: q is updated only when high
    input  wire [AW-1:0] raddr,                 // read address
    output reg  [W-1:0]  q = {W{1'b0}}          // read data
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

// --------------------------------------------------------------------------------------------------------------------
// tbl_writer: host table write window.
//
// The host writes a table entry as PIO values
//     tw_addr = {[31:28] table number, [27:16] unused, [15:0] entry index}
//     tw_data = {tw_d3, tw_d2, tw_d1, tw_d0} (128 bits)
// and then toggles tw_go[0]. This block synchronises the toggle into the table clock domain (3-stage shift register)
// and issues exactly one write pulse per toggle; by the time the pulse appears the PIO data registers have been stable
// for several cycles, so sel/addr/data are simply re-registered copies of them.
// The consumers compare sel with their table number and decode addr themselves.
// --------------------------------------------------------------------------------------------------------------------
module tbl_writer (
    input  wire         clk,                    // table clock domain
    input  wire [31:0]  tw_addr,                // PIO: {table[31:28], -, index[15:0]}
    input  wire [127:0] tw_data,                // PIO: entry data
    input  wire         tw_go,                  // PIO: toggles once per write
    output reg          we = 1'b0,              // one-cycle write strobe
    output reg  [3:0]   sel = 4'd0,             // table number
    output reg  [15:0]  addr = 16'd0,           // entry index
    output reg  [127:0] data = 128'd0           // entry data
);
    reg [3:0] sync_go = 4'd0;

    always @(posedge clk) begin
        sync_go <= {sync_go[2:0], tw_go};
        we      <= sync_go[2] ^ sync_go[3];     // edge of the synchronised toggle = one write
        sel     <= tw_addr[31:28];
        addr    <= tw_addr[15:0];
        data    <= tw_data;
    end
endmodule
