// SPDX-License-Identifier: MIT
// =====================================================================================================================
// pxin.v - a pixel source on its way to the canvas: position -> word number, then a clock crossing
//
// A pixel (x, y) is the 32-bit word number x + y * width of the canvas and of the host framebuffer.
//
// px_idx     bounds check (x < width, y < height, index inside a 2^21-word window), index = y * width + x in three
//            register stages.
// px_in      px_idx, then a dual-clock FIFO into the canvas's clock. A pixel that finds the FIFO full is dropped
//            and counted; a source that can wait watches afull instead.
// px_in3     the same for a source of up to three pixels per clock (the TCP engine): three px_idx, the valid
//            pixels packed into one FIFO word per clock, and on the canvas side the pixels of a word one after the
//            other, lane 0 first.
// =====================================================================================================================

// ---------------------------------------------------------------------------------------------------------------------
// px_idx - bounds check and index computation of one pixel source (three register stages)
// ---------------------------------------------------------------------------------------------------------------------
module px_idx (
    input  wire         clk,
    input  wire         clr,                    // counter clear (toggle)
    input  wire         en,                     // pixels are discarded while low
    input  wire [15:0]  width, height,          // canvas size (static)
    input  wire         px_v,                   // a pixel (one-cycle pulse)
    input  wire [15:0]  px_x, px_y,
    input  wire [23:0]  px_rgb,                 // {R, G, B}
    output wire         o_v,                    // the pixel, three cycles later
    output wire [20:0]  o_idx,                  // its word number in the canvas
    output wire [23:0]  o_rgb,
    output wire [31:0]  n_oob                   // pixels outside the canvas
);
    // stage 0: bounds, stage 1: y * width, stage 2: + x
    reg         v0 = 1'b0, v1 = 1'b0, v2 = 1'b0;
    reg  [15:0] x0 = 16'd0, y0 = 16'd0, x1 = 16'd0;
    reg  [23:0] c0 = 24'd0, c1 = 24'd0, c2 = 24'd0;
    reg  [31:0] prod = 32'd0, idx = 32'd0;
    reg  [31:0] c_oob = 32'd0;
    reg  [2:0]  sclr = 3'd0;
    wire        inb = (px_x < width) && (px_y < height);
    assign      o_v = v2 && (idx[31:21] == 11'd0);              // inside the 2^21-word window
    assign      o_idx = idx[20:0];
    assign      o_rgb = c2;
    always @(posedge clk) begin
        sclr <= {sclr[1:0], clr};
        v0   <= px_v && en && inb;
        x0   <= px_x;
        y0   <= px_y;
        c0   <= px_rgb;
        v1   <= v0;
        prod <= y0 * width;
        x1   <= x0;
        c1   <= c0;
        v2   <= v1;
        idx  <= prod + {16'd0, x1};
        c2   <= c1;
        if (px_v && en && !inb) c_oob <= c_oob + 32'd1;
        if (v2 && !o_v) c_oob <= c_oob + 32'd1;
        if (sclr[2] ^ sclr[1]) c_oob <= 32'd0;
    end
    assign n_oob = c_oob;
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// px_in - one pixel source with its clock crossing: px_idx, then a dual-clock FIFO of DEPTH pixels (a power of two)
// ---------------------------------------------------------------------------------------------------------------------
module px_in #(parameter DEPTH = 512) (
    input  wire         clk,                    // the source's clock
    input  wire         clr,                    // counter clear (toggle)
    input  wire         en,                     // pixels are discarded while low
    input  wire [15:0]  width, height,          // canvas size (static)
    input  wire         px_v,                   // a pixel (one-cycle pulse)
    input  wire [15:0]  px_x, px_y,
    input  wire [23:0]  px_rgb,                 // {R, G, B}
    // read side (another clock), show-ahead
    input  wire         rclk, arst,
    output wire         q_v,                    // a pixel is available
    output wire [20:0]  q_idx,                  // its word number in the canvas
    output wire [23:0]  q_rgb,
    input  wire         q_pop,
    output wire [31:0]  n_drop, n_oob,          // pixels dropped at the full FIFO / outside the canvas
    output reg          afull = 1'b0            // source clock: fewer than 64 places left (for a source that can wait)
);
    wire        wr, wfull, rempty;
    wire [$clog2(DEPTH)-1:0] wused;
    wire [20:0] idx;
    wire [23:0] rgb;
    wire [44:0] q;
    reg  [31:0] c_drop = 32'd0;
    reg  [2:0]  sclr = 3'd0;
    px_idx pi (.clk(clk), .clr(clr), .en(en), .width(width), .height(height), .px_v(px_v), .px_x(px_x), .px_y(px_y), .px_rgb(px_rgb),
               .o_v(wr), .o_idx(idx), .o_rgb(rgb), .n_oob(n_oob));
    always @(posedge clk) begin
        sclr <= {sclr[1:0], clr};
        afull <= wfull || (wused >= DEPTH - 64);
        if (wr && wfull) c_drop <= c_drop + 32'd1;
        if (sclr[2] ^ sclr[1]) c_drop <= 32'd0;
    end
    dcfifo #(.lpm_width(45), .lpm_numwords(DEPTH), .lpm_widthu($clog2(DEPTH)), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    f (.data({idx, rgb}), .wrreq(wr && !wfull), .wrclk(clk), .rdreq(q_pop && !rempty), .rdclk(rclk), .q(q), .rdempty(rempty), .wrfull(wfull),
       .aclr(arst), .eccstatus(), .rdfull(), .wrusedw(wused), .rdusedw(), .wrempty());
    assign q_v = !rempty;
    assign {q_idx, q_rgb} = q;
    assign n_drop = c_drop;
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// px_in3 - up to three pixels per clock with their clock crossing: three px_idx, a dual-clock FIFO of DEPTH words
// (a power of two) holding up to three pixels each, and a serialiser on the read side
// ---------------------------------------------------------------------------------------------------------------------
module px_in3 #(parameter DEPTH = 512) (
    input  wire         clk,                    // the source's clock
    input  wire         clr,                    // counter clear (toggle)
    input  wire         en,                     // pixels are discarded while low
    input  wire [15:0]  width, height,          // canvas size (static)
    input  wire [2:0]   px_v,                   // pixels of this clock, lane 0 is the oldest
    input  wire [47:0]  px_x, px_y,
    input  wire [71:0]  px_rgb,                 // {R, G, B} per lane
    // read side (another clock), show-ahead, one pixel at a time
    input  wire         rclk, arst,
    output wire         q_v,                    // a pixel is available
    output wire [20:0]  q_idx,                  // its word number in the canvas
    output wire [23:0]  q_rgb,
    input  wire         q_pop,
    output wire [31:0]  n_drop, n_oob,          // pixels dropped at the full FIFO / outside the canvas
    output reg          afull = 1'b0            // source clock: fewer than 64 places left (for a source that can wait)
);
    wire [2:0]  wv;
    wire [62:0] widx;
    wire [71:0] wrgb;
    wire [95:0] oob;
    genvar g;
    generate for (g = 0; g < 3; g = g + 1) begin : lane
        px_idx pi (.clk(clk), .clr(clr), .en(en), .width(width), .height(height), .px_v(px_v[g]), .px_x(px_x[16*g +: 16]), .px_y(px_y[16*g +: 16]),
                   .px_rgb(px_rgb[24*g +: 24]), .o_v(wv[g]), .o_idx(widx[21*g +: 21]), .o_rgb(wrgb[24*g +: 24]), .n_oob(oob[32*g +: 32]));
    end endgenerate
    assign n_oob = oob[31:0] + oob[63:32] + oob[95:64];
    // write side: the valid pixels move to the low places of the word, in lane order ({index, colour} per place)
    wire [44:0] w0 = {widx[20:0], wrgb[23:0]}, w1 = {widx[41:21], wrgb[47:24]}, w2 = {widx[62:42], wrgb[71:48]};
    reg  [1:0]  cn = 2'd0;                      // pixels in the word
    reg  [134:0] cw = 135'd0;
    always @(posedge clk) begin
        cn <= {1'b0, wv[0]} + {1'b0, wv[1]} + {1'b0, wv[2]};
        cw[44:0]   <= wv[0] ? w0 : wv[1] ? w1 : w2;
        cw[89:45]  <= (wv[0] && wv[1]) ? w1 : w2;
        cw[134:90] <= w2;
    end
    wire        wfull, rempty;
    wire [$clog2(DEPTH)-1:0] wused;
    wire [136:0] q;
    reg  [31:0] c_drop = 32'd0;
    reg  [2:0]  sclr = 3'd0;
    always @(posedge clk) begin
        sclr <= {sclr[1:0], clr};
        afull <= wfull || (wused >= DEPTH - 64);
        if (cn != 2'd0 && wfull) c_drop <= c_drop + {30'd0, cn};
        if (sclr[2] ^ sclr[1]) c_drop <= 32'd0;
    end
    assign n_drop = c_drop;
    wire        take;                           // the read side loads the FIFO's head
    dcfifo #(.lpm_width(137), .lpm_numwords(DEPTH), .lpm_widthu($clog2(DEPTH)), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    f (.data({cn, cw}), .wrreq(cn != 2'd0 && !wfull), .wrclk(clk), .rdreq(take), .rdclk(rclk), .q(q), .rdempty(rempty), .wrfull(wfull),
       .aclr(arst), .eccstatus(), .rdfull(), .wrusedw(wused), .rdusedw(), .wrempty());
    // read side: the word being handed out; its next pixel is always in the low place, a pop moves the rest down
    reg  [1:0]  hn = 2'd0;                      // pixels left
    reg  [134:0] hw = 135'd0;
    assign      take = !rempty && (hn == 2'd0 || (q_pop && hn == 2'd1));
    assign      q_v = (hn != 2'd0);
    assign      q_idx = hw[44:24];
    assign      q_rgb = hw[23:0];
    always @(posedge rclk or posedge arst) begin
        if (arst)
            hn <= 2'd0;
        else if (take)
            hn <= q[136:135];
        else if (q_pop)
            hn <= hn - 2'd1;
    end
    always @(posedge rclk) begin
        if (take)
            hw <= q[134:0];
        else if (q_pop)
            hw <= {45'd0, hw[134:45]};
    end
endmodule
