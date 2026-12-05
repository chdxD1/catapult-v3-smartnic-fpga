// Milestone 2: PCIe Gen3 x4 endpoint (hard IP mode wrala=2; plain Avalon-MM cannot do Gen3 x8) (Avalon-MM hard IP) exposing LEDs and ID registers on BAR0.
// PCI IDs 1172:ca7a, subsystem 1172:0001. Register map in pcie_leds_sys.tcl.
module pcie_leds (
    input  wire       clk_u59,       // 100 MHz
    input  wire       clk_pcie1,     // 100 MHz PCIe refclk, interface #1 (edge lanes 1-8)
    input  wire       pcie1_perstn,
    input  wire [3:0] pcie1_rx,     // lanes 0-3 of PCIe interface #1
    output wire [3:0] pcie1_tx,
    output wire [8:0] leds
);
    wire [8:0]  leds_pio;
    wire [31:0] scratch_unused;
    wire [1:0]  currentspeed;
    wire [3:0]  lane_act;
    wire [4:0]  ltssmstate;
    wire        dlup, derr_rpl, derr_cor_ext_rpl, derr_cor_ext_rcv;
    wire [31:0] status = {17'd0, derr_cor_ext_rcv, derr_cor_ext_rpl, derr_rpl, dlup, ltssmstate, lane_act, currentspeed};
    reg  [31:0] uptime  = 32'd0;     // seconds since configuration
    reg  [26:0] prescale = 27'd0;    // 100e6 cycles = 1 s
    reg  [26:0] hb = 27'd0;          // heartbeat on the 100 MHz oscillator
    // Power-on reset for the PCIe hard IP: after a JTAG reconfiguration PERST stays high, so nothing
    // else resets the IP's application side. Hold npor low for 2^19 cycles (5.2 ms) after configuration.
    reg  [19:0] por_cnt = 20'd0;
    wire        npor = por_cnt[19];
    always @(posedge clk_u59) if (!por_cnt[19]) por_cnt <= por_cnt + 20'd1;

    always @(posedge clk_u59) begin
        hb <= hb + 27'd1;
        if (prescale == 27'd99_999_999) begin
            prescale <= 27'd0;
            uptime   <= uptime + 32'd1;
        end else
            prescale <= prescale + 27'd1;
    end

    // LED[8] = heartbeat (FPGA alive even without PCIe), LED[7:0] = host-controlled
    assign leds = {hb[26], leds_pio[7:0]};

    pcie_leds_sys u_sys (
        .pcie_refclk_clk      (clk_pcie1),
        .pcie_npor_npor       (npor),
        .pcie_npor_pin_perst  (pcie1_perstn),
        .pcie_serial_rx_in0   (pcie1_rx[0]),
        .pcie_serial_rx_in1   (pcie1_rx[1]),
        .pcie_serial_rx_in2   (pcie1_rx[2]),
        .pcie_serial_rx_in3   (pcie1_rx[3]),
        .pcie_serial_tx_out0  (pcie1_tx[0]),
        .pcie_serial_tx_out1  (pcie1_tx[1]),
        .pcie_serial_tx_out2  (pcie1_tx[2]),
        .pcie_serial_tx_out3  (pcie1_tx[3]),
        .pcie_ctrl_test_in    (32'h0000_0000),
        .pcie_ctrl_simu_mode_pipe (1'b0),
        .scratch_export       (scratch_unused),
        .status_export        (status),
        .pcie_speed_currentspeed     (currentspeed),
        .pcie_status_lane_act        (lane_act),
        .pcie_status_ltssmstate      (ltssmstate),
        .pcie_status_dlup            (dlup),
        .pcie_status_derr_rpl        (derr_rpl),
        .pcie_status_derr_cor_ext_rpl(derr_cor_ext_rpl),
        .pcie_status_derr_cor_ext_rcv(derr_cor_ext_rcv),
        .leds_export          (leds_pio),
        .magic_export         (32'hCA7A0001),
        .uptime_export        (uptime)
    );
endmodule
