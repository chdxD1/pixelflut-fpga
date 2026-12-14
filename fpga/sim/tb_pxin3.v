// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// px_in3: random patterns of up to three pixels per clock go in; the pixels must come out one at a time in lane
// order, with random pauses of the reader.
module tb_pxin3;
    reg clk = 0, rclk = 0;
    always #3.1 clk = ~clk;
    always #1.875 rclk = ~rclk;
    reg  [2:0]  pv = 0;
    reg  [47:0] px = 0, py = 0;
    reg  [71:0] prgb = 0;
    wire        qv, afull;
    wire [20:0] qidx;
    wire [23:0] qrgb;
    reg         pop_en = 0;
    wire        qpop = qv && pop_en;
    wire [31:0] nd, no;
    px_in3 #(.DEPTH(512)) dut (.clk(clk), .clr(1'b0), .en(1'b1), .width(16'd1920), .height(16'd1080), .px_v(pv), .px_x(px), .px_y(py), .px_rgb(prgb),
                               .rclk(rclk), .arst(1'b0), .q_v(qv), .q_idx(qidx), .q_rgb(qrgb), .q_pop(qpop), .n_drop(nd), .n_oob(no), .afull(afull));
    reg  [44:0] exp [0:65535];
    integer     we = 0, re = 0, n, l, fails = 0;
    reg  [31:0] r;
    reg  [20:0] ei;
    reg  [23:0] ec;
    always @(posedge rclk) begin
        pop_en <= ($random & 3) != 0;
        if (qpop) begin
            if ({qidx, qrgb} !== exp[re]) begin fails = fails + 1; if (fails < 5) $display("FAIL: pixel %0d = %h, expected %h", re, {qidx, qrgb}, exp[re]); end
            re = re + 1;
        end
    end
    initial begin
        repeat (10) @(posedge clk);
        for (n = 0; n < 20000; n = n + 1) begin
            @(negedge clk);
            r = $random;
            pv = afull ? 3'd0 : r[2:0];
            for (l = 0; l < 3; l = l + 1) begin
                px[16*l +: 16] = (n * 3 + l) % 1920; py[16*l +: 16] = (n + l) % 1080; prgb[24*l +: 24] = n * 4 + l;
                ei = ((n + l) % 1080) * 1920 + ((n * 3 + l) % 1920); ec = n * 4 + l;
                if (pv[l]) begin exp[we] = {ei, ec}; we = we + 1; end
            end
        end
        @(negedge clk); pv = 0;
        repeat (4000) @(posedge rclk);
        if (re != we || nd != 0) begin fails = fails + 1; $display("FAIL: %0d pixels out of %0d, %0d dropped", re, we, nd); end
        $display("tb_pxin3: %0d failures, %0d pixels", fails, re);
        $finish;
    end
endmodule
