// Milestone 2: PCIe Gen3 x4 endpoint (hard IP mode wrala=2; plain Avalon-MM cannot do Gen3 x8) (Avalon-MM hard IP) exposing LEDs and ID registers on BAR0.
// PCI IDs 1172:ca7a, subsystem 1172:0001. Register map in flashdump_sys.tcl.
// Flash reader: ASMI Parallel (EPCQ-L1024 = N25Q00AA) streamed into a 16 KiB buffer, controlled from
// the host through PIOs. Read-only by construction: asmi wren is tied low.
module flashdump (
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

    // ---- 25 MHz flash clock domain (clk_u59 / 4) ----
    reg  [1:0]  div4 = 2'd0;
    always @(posedge clk_u59) div4 <= div4 + 2'd1;
    wire        clk25 = div4[1];
    reg  [7:0]  rst25_cnt = 8'd0;
    wire        rst25 = ~rst25_cnt[7];
    always @(posedge clk25) if (!rst25_cnt[7]) rst25_cnt <= rst25_cnt + 8'd1;

    // control from the host (coreclk domain PIOs), consumed in the clk25 domain
    wire [31:0] faddr;
    wire [21:0] fctl;             // [13:0] len-1, [16] start toggle, [17] en4b first, [21:19] sce
    reg  [2:0]  start_sync = 3'd0;
    always @(posedge clk25) start_sync <= {start_sync[1:0], fctl[16]};
    wire        start = start_sync[1] ^ start_sync[2];

    // ASMI signals
    wire        asmi_busy, asmi_dvalid;
    wire [7:0]  asmi_data;
    reg         asmi_read = 1'b0, asmi_rden = 1'b0, asmi_en4b = 1'b0;
    reg  [31:0] asmi_addr = 32'd0;

    // buffer write port (clk25 domain)
    reg         bw_write = 1'b0;
    reg  [11:0] bw_addr = 12'd0;
    reg  [31:0] bw_data = 32'd0;
    reg  [3:0]  bw_be = 4'd0;

    localparam S_IDLE = 4'd0, S_EN4B = 4'd1, S_EN4B_WAIT = 4'd2, S_READ = 4'd3, S_STREAM = 4'd4, S_FINISH = 4'd5, S_DONE = 4'd6;
    reg  [3:0]  st = S_IDLE;
    reg  [13:0] len_m1 = 14'd0;
    reg  [15:0] nbytes = 16'd0;
    reg         done = 1'b0;
    reg         want_en4b = 1'b0;

    always @(posedge clk25) begin
        asmi_read <= 1'b0; asmi_en4b <= 1'b0; bw_write <= 1'b0;
        if (rst25) begin
            st <= S_IDLE; asmi_rden <= 1'b0; done <= 1'b0; nbytes <= 16'd0;
        end else case (st)
        S_IDLE: if (start) begin
            len_m1 <= fctl[13:0]; asmi_addr <= faddr; nbytes <= 16'd0; done <= 1'b0; want_en4b <= fctl[17];
            st <= fctl[17] ? S_EN4B : S_READ;
        end
        S_EN4B: if (!asmi_busy) begin asmi_en4b <= 1'b1; st <= S_EN4B_WAIT; end
        S_EN4B_WAIT: if (!asmi_busy && !asmi_en4b) st <= S_READ;
        S_READ: if (!asmi_busy) begin asmi_read <= 1'b1; asmi_rden <= 1'b1; st <= S_STREAM; end
        S_STREAM: begin
            if (asmi_dvalid) begin
                bw_write <= 1'b1; bw_addr <= nbytes[13:2]; bw_data <= {4{asmi_data}}; bw_be <= 4'b0001 << nbytes[1:0];
                nbytes <= nbytes + 16'd1;
                if (nbytes[13:0] == len_m1) begin asmi_rden <= 1'b0; st <= S_FINISH; end
            end
        end
        S_FINISH: if (!asmi_busy) st <= S_DONE;
        S_DONE: begin done <= 1'b1; st <= S_IDLE; end
        endcase
    end
    wire [31:0] fstat = {nbytes, 8'd0, st, asmi_busy, done, (st != S_IDLE), 1'b0};

    flashdump_sys u_sys (
        .faddr_export         (faddr),
        .fctl_export          (fctl),
        .fstat_export         (fstat),
        .buf_clk2_clk         (clk25),
        .buf_reset2_reset     (rst25),
        .buf_reset2_reset_req (1'b0),
        .buf_s2_address       (bw_addr),
        .buf_s2_chipselect    (bw_write),
        .buf_s2_clken         (1'b1),
        .buf_s2_write         (bw_write),
        .buf_s2_writedata     (bw_data),
        .buf_s2_byteenable    (bw_be),
        .buf_s2_readdata      (),
        .asmi_clkin_clk       (clk25),
        .asmi_reset_reset     (rst25),
        .asmi_addr_addr       (asmi_addr),
        .asmi_read_read       (asmi_read),
        .asmi_rden_rden       (asmi_rden),
        .asmi_en4b_addr_en4b_addr (asmi_en4b),
        .asmi_wren_wren       (1'b0),              // never write
        .asmi_sce_sce         (fctl[21:19]),
        .asmi_busy_busy       (asmi_busy),
        .asmi_data_valid_data_valid (asmi_dvalid),
        .asmi_dataout_dataout (asmi_data),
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
