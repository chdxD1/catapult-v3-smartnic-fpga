// Two frame-word sources with descriptors onto one stream; strict priority to source 1 between frames.
module fw_arb (
    input  wire         clk,
    input  wire         v0, sop0, eop0, err0, input wire [5:0] lb0, input wire [255:0] d0, input wire [185:0] desc0, output wire rdy0,
    input  wire         v1, sop1, eop1, err1, input wire [5:0] lb1, input wire [255:0] d1, input wire [185:0] desc1, output wire rdy1,
    output wire         ov, osop, oeop, oerr, output wire [5:0] olb, output wire [255:0] od, output wire [185:0] odesc, input wire ordy
);
    reg sel = 1'b0, busy = 1'b0;
    wire pick1 = busy ? sel : v1;              // between frames: source 1 if it has something
    wire pick0 = busy ? !sel : (!v1 && v0);
    assign ov = pick1 ? v1 : (pick0 ? v0 : 1'b0);
    assign osop = pick1 ? sop1 : sop0; assign oeop = pick1 ? eop1 : eop0; assign oerr = pick1 ? err1 : err0;
    assign olb = pick1 ? lb1 : lb0; assign od = pick1 ? d1 : d0; assign odesc = pick1 ? desc1 : desc0;
    assign rdy1 = pick1 && ordy; assign rdy0 = pick0 && ordy;
    always @(posedge clk) if (ov && ordy) begin
        if (!busy) begin busy <= !oeop; sel <= pick1; end
        else if (oeop) busy <= 1'b0;
    end
endmodule
