// SPDX-License-Identifier: MIT
// =====================================================================================================================
// pxline.v - decoder of one "PX x y colour" line, six register stages, a line per clock
//
// Input: a line without its newline, left-aligned, zeros behind it. Recognised: "PX ", x (1-5 digits), a space,
// y (1-5 digits), a space, the colour as 2, 6 or 8 hex digits (grey, rrggbb, rrggbbaa), an optional carriage return
// at the end. Anything else comes out with o_ok = 0, with the line itself, for a caller that knows what to do with
// it (pixel read, SIZE, HELP, text that is no command).
//
//   1  carriage return, "PX ", number of x digits and the space behind them
//   2  x digits; the rest of the line moves to byte 0
//   3  x: sums of its low three and high two digits; y digits, colour digits
//   4  x in binary; y: the two sums
//   5  y in binary
//   6  outputs
// Coordinates above 65535 come out as 65535 (outside every canvas).
// =====================================================================================================================
module px_line (
    input  wire         clk,
    input  wire         en,                     // the pipeline moves
    input  wire         clr,                    // drop everything in it
    input  wire         i_v,
    input  wire [255:0] i_d,
    input  wire [5:0]   i_n,                    // length of the line (0..31)
    output reg          o_v = 1'b0,             // a line comes out
    output reg          o_ok = 1'b0,            // it is a pixel write
    output reg          o_skip = 1'b0,          // ... with alpha 00: nothing to paint
    output reg  [15:0]  o_x = 16'd0, o_y = 16'd0,
    output reg  [23:0]  o_rgb = 24'd0,
    output reg  [255:0] o_d = 256'd0,           // the line as it came in
    output reg  [5:0]   o_n = 6'd0,
    output wire         busy                    // a line is inside (the output register included)
);
    function        isdig; input [7:0] b; begin isdig = (b[7:4] == 4'h3) && (b[3:0] <= 4'd9); end endfunction
    function        ishex; input [7:0] b; begin ishex = isdig(b) || (b >= "a" && b <= "f") || (b >= "A" && b <= "F"); end endfunction
    function [3:0]  hexv;  input [7:0] b; begin hexv = isdig(b) ? b[3:0] : b[3:0] + 4'd9; end endfunction
    // five decimal digits -> binary in two steps, as shifted sums (no multipliers):
    // 10 = 8 + 2, 100 = 64 + 32 + 4, 1000 = 1024 - 16 - 8, 10000 = 8192 + 2048 - 256 + 16
    function [16:0] dec_lo; input [11:0] d; reg [16:0] a, b, c; begin       // units, tens, hundreds
        a = {13'd0, d[3:0]};
        b = {13'd0, d[7:4]};
        c = {13'd0, d[11:8]};
        dec_lo = a + (b << 3) + (b << 1) + (c << 6) + (c << 5) + (c << 2);
    end endfunction
    function [16:0] dec_hi; input [7:0] d; reg [16:0] e, f; begin           // thousands, ten thousands
        e = {13'd0, d[3:0]};
        f = {13'd0, d[7:4]};
        dec_hi = (e << 10) - (e << 4) - (e << 3) + (f << 13) + (f << 11) - (f << 8) + (f << 4);
    end endfunction
    // number of leading decimal digits (0..5) among five bytes
    function [2:0]  ndig; input [39:0] b; begin
        ndig = !isdig(b[7:0]) ? 3'd0 : !isdig(b[15:8]) ? 3'd1 : !isdig(b[23:16]) ? 3'd2 : !isdig(b[31:24]) ? 3'd3 : !isdig(b[39:32]) ? 3'd4 : 3'd5;
    end endfunction
    // the first n (1..5) of five digit bytes as five nibbles, right-aligned
    function [19:0] digs; input [39:0] b; input [2:0] n; begin
        case (n)
            3'd1:    digs = {16'd0, b[3:0]};
            3'd2:    digs = {12'd0, b[3:0], b[11:8]};
            3'd3:    digs = {8'd0, b[3:0], b[11:8], b[19:16]};
            3'd4:    digs = {4'd0, b[3:0], b[11:8], b[19:16], b[27:24]};
            default: digs = {b[3:0], b[11:8], b[19:16], b[27:24], b[35:32]};
        endcase
    end endfunction

    reg          l1_v = 1'b0, l2_v = 1'b0, l3_v = 1'b0, l4_v = 1'b0, l5_v = 1'b0;
    reg  [255:0] l1_d = 256'd0, l2_d = 256'd0, l3_d = 256'd0, l4_d = 256'd0, l5_d = 256'd0;   // the line travels along
    reg  [5:0]   l1_n = 6'd0, l2_n = 6'd0, l3_n = 6'd0, l4_n = 6'd0, l5_n = 6'd0;
    reg  [5:0]   t1_n = 6'd0;                    // stage 1: length without a trailing carriage return
    reg          t1_ok = 1'b0;                   //          "PX ", 1-5 digits, a space
    reg  [2:0]   t1_xd = 3'd0;                   //          number of x digits
    reg  [19:0]  t2_x = 20'd0;                   // stage 2: x digits, right-aligned
    reg  [167:0] t2_r = 168'd0;                  //          the line from y on
    reg  [5:0]   t2_n = 6'd0;                    //          its length
    reg          t2_ok = 1'b0;
    reg  [16:0]  t3_xl = 17'd0, t3_xh = 17'd0;   // stage 3: the two sums of x
    reg  [19:0]  t3_y = 20'd0;                   //          y digits, right-aligned
    reg  [31:0]  t3_c = 32'd0;                   //          colour digits as written
    reg  [3:0]   t3_cn = 4'd0;                   //          their number
    reg          t3_ok = 1'b0;
    reg  [16:0]  t4_x = 17'd0;                   // stage 4: x
    reg  [16:0]  t4_yl = 17'd0, t4_yh = 17'd0;   //          the two sums of y
    reg  [31:0]  t4_c = 32'd0;
    reg  [3:0]   t4_cn = 4'd0;
    reg          t4_ok = 1'b0;
    reg  [16:0]  t5_x = 17'd0, t5_y = 17'd0;     // stage 5: x and y
    reg  [31:0]  t5_c = 32'd0;
    reg  [3:0]   t5_cn = 4'd0;
    reg          t5_ok = 1'b0;
    assign busy = l1_v || l2_v || l3_v || l4_v || l5_v || o_v;

    wire [5:0]   d1_n  = (i_n != 6'd0 && i_d[8*(i_n[4:0] - 5'd1) +: 8] == 8'h0D) ? i_n - 6'd1 : i_n;
    wire [2:0]   d1_xd = ndig(i_d[63:24]);
    wire [7:0]   d1_sp = i_d[8*(4'd3 + {1'b0, d1_xd}) +: 8];            // the byte after the x digits
    wire [5:0]   d2_hd = 6'd4 + {3'd0, t1_xd};                          // bytes up to and including the first space
    wire [2:0]   d3_yd = ndig(t2_r[39:0]);
    wire [7:0]   d3_sp = t2_r[8*d3_yd +: 8];
    wire [63:0]  d3_cb = t2_r[8*({1'b0, d3_yd} + 4'd1) +: 64];          // the colour bytes
    wire [5:0]   d3_cn = t2_n - {3'd0, d3_yd} - 6'd1;
    reg          d3_hx;                                                  // the first d3_cn colour bytes are hex digits
    reg  [31:0]  d3_cv;
    integer      di;
    always @(*) begin
        d3_hx = 1'b1;
        for (di = 0; di < 8; di = di + 1) begin
            d3_cv[4*(7-di) +: 4] = hexv(d3_cb[8*di +: 8]);
            if (di < d3_cn && !ishex(d3_cb[8*di +: 8])) d3_hx = 1'b0;
        end
    end

    always @(posedge clk) begin
        if (en) begin
            // 1
            l1_v <= i_v;
            l1_d <= i_d;
            l1_n <= i_n;
            t1_n <= d1_n;
            t1_xd <= d1_xd;
            t1_ok <= (i_d[23:0] == {" ", "X", "P"}) && (d1_xd != 3'd0) && (d1_sp == " ");
            // 2
            l2_v <= l1_v;
            l2_d <= l1_d;
            l2_n <= l1_n;
            t2_x <= digs(l1_d[63:24], t1_xd);
            t2_r <= l1_d[8*d2_hd +: 168];
            t2_n <= t1_n - d2_hd;
            t2_ok <= t1_ok && (t1_n > d2_hd) && (t1_n - d2_hd <= 6'd14);
            // 3
            l3_v <= l2_v;
            l3_d <= l2_d;
            l3_n <= l2_n;
            t3_xl <= dec_lo(t2_x[11:0]);
            t3_xh <= dec_hi(t2_x[19:12]);
            t3_y <= digs(t2_r[39:0], d3_yd);
            t3_c <= d3_cv;
            t3_cn <= d3_cn[3:0];
            t3_ok <= t2_ok && (d3_yd != 3'd0) && (d3_sp == " ") && (d3_cn == 6'd2 || d3_cn == 6'd6 || d3_cn == 6'd8) && d3_hx;
            // 4
            l4_v <= l3_v;
            l4_d <= l3_d;
            l4_n <= l3_n;
            t4_x <= t3_xl + t3_xh;
            t4_yl <= dec_lo(t3_y[11:0]);
            t4_yh <= dec_hi(t3_y[19:12]);
            t4_c <= t3_c;
            t4_cn <= t3_cn;
            t4_ok <= t3_ok;
            // 5
            l5_v <= l4_v;
            l5_d <= l4_d;
            l5_n <= l4_n;
            t5_x <= t4_x;
            t5_y <= t4_yl + t4_yh;
            t5_c <= t4_c;
            t5_cn <= t4_cn;
            t5_ok <= t4_ok;
            // 6
            o_v <= l5_v;
            o_ok <= t5_ok;
            o_skip <= (t5_cn == 4'd8) && (t5_c[7:0] == 8'h00);
            o_x <= t5_x[16] ? 16'hFFFF : t5_x[15:0];
            o_y <= t5_y[16] ? 16'hFFFF : t5_y[15:0];
            o_rgb <= (t5_cn == 4'd2) ? {3{t5_c[31:24]}} : t5_c[31:8];
            o_d <= l5_d;
            o_n <= l5_n;
        end
        if (clr) begin
            l1_v <= 1'b0;
            l2_v <= 1'b0;
            l3_v <= 1'b0;
            l4_v <= 1'b0;
            l5_v <= 1'b0;
            o_v <= 1'b0;
        end
    end
endmodule
