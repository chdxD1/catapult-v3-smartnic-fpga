// Milestone 1 for the Catapult v3 "Longs Peak" card: LED chaser on the 9 board LEDs.
// Clock: U59 100 MHz. LED[8] is a 1.5 Hz heartbeat, LED[7:0] a Larson scanner.
// Works for either LED polarity: one LED differs from the other seven at any time.
module blinky (
    input  wire       clk_u59,   // 100 MHz, PIN_AP20
    output reg  [8:0] leds
);
    reg [26:0] div = 27'd0;           // 2^26 / 100e6 = 0.67 s per heartbeat half period
    reg [2:0]  pos = 3'd0;
    reg        dir = 1'b0;
    wire       tick = (div[22:0] == 23'd0);   // every 83.9 ms

    always @(posedge clk_u59) begin
        div <= div + 27'd1;
        if (tick) begin
            if (dir == 1'b0) begin
                if (pos == 3'd7) begin dir <= 1'b1; pos <= 3'd6; end
                else pos <= pos + 3'd1;
            end else begin
                if (pos == 3'd0) begin dir <= 1'b0; pos <= 3'd1; end
                else pos <= pos - 3'd1;
            end
        end
        leds[7:0] <= 8'b1 << pos;
        leds[8]   <= div[26];
    end
endmodule
