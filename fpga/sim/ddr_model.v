// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// Behavioural stand-in for the hard memory controller's Avalon-MM port: 576-bit words, byte enables, burst reads,
// random ready and random gaps in the read data. It holds the 129600 words of the canvas and, at {2'b01, region,
// pointer}, the first 1024 words of each of the 127 region logs (canvas_log with LOGW = 10). Reports requests outside
// these and a second read while one is outstanding. The memory starts with random contents.
module ddr_model (
    input  wire         uclk,
    output reg          amm_ready = 1'b0,
    input  wire         amm_read, amm_write,
    input  wire [24:0]  amm_address,
    output reg  [575:0] amm_readdata,
    input  wire [575:0] amm_writedata,
    input  wire [6:0]   amm_burstcount,
    input  wire [71:0]  amm_byteenable,
    output reg          amm_readdatavalid = 1'b0
);
    reg  [575:0] ddr [0:262143];
    // index into ddr and legality of an address
    function [17:0] mi; input [24:0] a; begin mi = a[23] ? 18'd131072 + {1'd0, a[22:16], a[9:0]} : {1'b0, a[16:0]}; end endfunction
    function ok; input [24:0] a; begin ok = a[23] ? (a[24] == 1'b0 && a[22:16] < 7'd127 && a[15:10] == 6'd0) : (a < 25'd129600); end endfunction
    reg  [24:0]  q_a [0:255];
    integer      q_w = 0, q_r = 0, lat = 0, bi, i, fails = 0, n_wr = 0, n_rd = 0;
    initial for (i = 0; i < 262144; i = i + 1) ddr[i] = {18{$random}};
    always @(posedge uclk) begin
        amm_ready <= ($random & 7) != 0 && (q_w - q_r) < 100;
        amm_readdatavalid <= 0;
        if (amm_write && amm_ready) begin
            if (!ok(amm_address) || amm_burstcount != 1) begin fails = fails + 1; $display("FAIL: memory write at %0d, burst %0d", amm_address, amm_burstcount); end
            for (bi = 0; bi < 72; bi = bi + 1)
                if (amm_byteenable[bi]) ddr[mi(amm_address)][8*bi +: 8] = amm_writedata[8*bi +: 8];
            n_wr = n_wr + 1;
        end
        if (amm_read && amm_ready) begin
            if (!ok(amm_address) || !ok(amm_address + amm_burstcount - 1)) begin fails = fails + 1; $display("FAIL: memory read at %0d, burst %0d", amm_address, amm_burstcount); end
            if (q_w != q_r) begin fails = fails + 1; $display("FAIL: a second read while one is outstanding"); end
            for (bi = 0; bi < amm_burstcount; bi = bi + 1) begin
                q_a[q_w % 256] = amm_address + bi;
                q_w = q_w + 1;
            end
            n_rd = n_rd + 1;
            lat = 8;
        end
        if (lat > 1) lat = lat - 1;
        else if (q_r < q_w && ($random & 3) != 0) begin
            amm_readdata <= ddr[mi(q_a[q_r % 256])];
            amm_readdatavalid <= 1;
            q_r = q_r + 1;
        end
    end
endmodule
