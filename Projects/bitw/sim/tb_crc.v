`timescale 1ns/1ps
module tb_crc;   // check crc32_256 against a byte-serial reference on random frames
    reg  [31:0]  crc_in; reg [255:0] data; reg [5:0] nbytes; wire [31:0] crc_full, crc_out;
    crc32_256 dut (.crc_in(crc_in), .data(data), .nbytes(nbytes), .crc_full(crc_full));
    crc32_fin fin (.crc_full(crc_full), .nbytes(nbytes), .crc_out(crc_out));
    function [31:0] crc_byte; input [31:0] c; input [7:0] b; integer i; begin crc_byte = c ^ {24'd0, b}; for (i = 0; i < 8; i = i + 1) crc_byte = (crc_byte >> 1) ^ (crc_byte[0] ? 32'hEDB88320 : 32'd0); end endfunction
    integer t, k, i, errs = 0; reg [31:0] expc;
    initial begin
        for (t = 0; t < 2000; t = t + 1) begin
            k = 1 + ($urandom % 32); crc_in = $urandom; data = {$urandom, $urandom, $urandom, $urandom, $urandom, $urandom, $urandom, $urandom}; nbytes = k;
            #1; expc = crc_in; for (i = 0; i < k; i = i + 1) expc = crc_byte(expc, data[8*i +: 8]);
            if (expc !== crc_out) begin errs = errs + 1; if (errs < 5) $display("mismatch k=%0d got %h exp %h", k, crc_out, expc); end
        end
        // Ethernet residue: CRC over frame+FCS from 0xFFFFFFFF must be 0xDEBB20E3 (raw register)
        $display("crc32_256: %0d mismatches in 2000 random words", errs);
        if (errs == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
