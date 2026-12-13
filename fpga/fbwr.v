// SPDX-License-Identifier: MIT
// =====================================================================================================================
// fbwr.v - framebuffer writer: pixels -> PCIe memory writes into the host's framebuffer (the "direct" back end)
//
// This back end writes every pixel to the host as it arrives: exact 24-bit colour and no card memory, but the PCIe
// bridge takes about 9 clocks per write, so scattered pixels saturate at 27.8 M/s (measured), below the 40G line
// rate. Rows sent in order are combined and reach 161 M pixels/s. The default back end is canvas.v.
//
// The framebuffer lives in host RAM: 8 MiB = eight 1 MiB DMA chunks whose bus addresses the driver writes into
// the chunk table here. A pixel (x, y) is the 32-bit word number x + y * width of that buffer, stored as the
// bytes B, G, R, 0 (V4L2 XBGR32, the 32-bit format video software agrees on).
//
// Position in the datapath:
//   pxrx   (QSFP RX clock) --px--> px_in A --dcfifo--\
//   tcpeng (QSFP TX clock) --px--> px_in B --dcfifo--+--> merge -> write combiner -> Avalon-MM master -> hip.txs
//                                                        (all in the PCIe application clock)
//
// px_idx     bounds check (x < width, y < height, index inside the 8 MiB window), index = y * width + x in three
//            register stages.
// px_in      px_idx, then a 512-deep dual-clock FIFO. A pixel that finds the FIFO full is dropped.
// combiner   pixels are collected per 64-byte line (16 pixels, 4 beats of 128 bit). A pixel is merged into the
//            open line when it extends the stored run by one at its end or overwrites a pixel of the run; anything
//            else (or 255 idle cycles) flushes the line to the output stage and opens a new one. A client that
//            sends rows in order therefore costs one TLP per 16 pixels, random pixels one TLP each.
// master     one Avalon-MM burst per flushed line (three cycles of preparation, then the beats): only the beats that hold pixels, byte enables contiguous
//            (the TXS port requires that), never across a 64-byte boundary.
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
    output wire [20:0]  o_idx,                  // its word number in the framebuffer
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
// px_in - one pixel source with its clock crossing: px_idx, then a 512-deep dual-clock FIFO
// ---------------------------------------------------------------------------------------------------------------------
module px_in (
    input  wire         clk,                    // the source's clock
    input  wire         clr,                    // counter clear (toggle)
    input  wire         en,                     // writer enabled (pixels are discarded otherwise)
    input  wire [15:0]  width, height,          // canvas size (static)
    input  wire         px_v,                   // a pixel (one-cycle pulse)
    input  wire [15:0]  px_x, px_y,
    input  wire [23:0]  px_rgb,                 // {R, G, B}
    // read side (another clock), show-ahead
    input  wire         rclk, arst,
    output wire         q_v,                    // a pixel is available
    output wire [20:0]  q_idx,                  // its word number in the framebuffer
    output wire [23:0]  q_rgb,
    input  wire         q_pop,
    output wire [31:0]  n_drop, n_oob           // pixels dropped at the full FIFO / outside the canvas
);
    wire        wr, wfull, rempty;
    wire [20:0] idx;
    wire [23:0] rgb;
    wire [44:0] q;
    reg  [31:0] c_drop = 32'd0;
    reg  [2:0]  sclr = 3'd0;
    px_idx pi (.clk(clk), .clr(clr), .en(en), .width(width), .height(height), .px_v(px_v), .px_x(px_x), .px_y(px_y), .px_rgb(px_rgb),
               .o_v(wr), .o_idx(idx), .o_rgb(rgb), .n_oob(n_oob));
    always @(posedge clk) begin
        sclr <= {sclr[1:0], clr};
        if (wr && wfull) c_drop <= c_drop + 32'd1;
        if (sclr[2] ^ sclr[1]) c_drop <= 32'd0;
    end
    dcfifo #(.lpm_width(45), .lpm_numwords(512), .lpm_widthu(9), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    f (.data({idx, rgb}), .wrreq(wr && !wfull), .wrclk(clk), .rdreq(q_pop && !rempty), .rdclk(rclk), .q(q), .rdempty(rempty), .wrfull(wfull),
       .aclr(arst), .eccstatus(), .rdfull(), .wrusedw(), .rdusedw(), .wrempty());
    assign q_v = !rempty;
    assign {q_idx, q_rgb} = q;
    assign n_drop = c_drop;
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// fbwr - merge of the two sources, write combiner, Avalon-MM write master (PCIe application clock)
// ---------------------------------------------------------------------------------------------------------------------
module fbwr (
    input  wire         clk,                    // PCIe application clock (coreclkout_hip)
    input  wire         clr,                    // counter clear (toggle)
    // the two pixel FIFOs (show-ahead)
    input  wire         a_v, b_v,
    input  wire [20:0]  a_idx, b_idx,
    input  wire [23:0]  a_rgb, b_rgb,
    output wire         a_pop, b_pop,
    // chunk table write: tbl[tbl_set[2:0]] <= {tbl_hi, tbl_lo} on a toggle of tbl_set[4] (registers, other clock)
    input  wire [31:0]  tbl_lo, tbl_hi,
    input  wire [4:0]   tbl_set,
    // Avalon-MM write master to hip.txs (64-bit PCIe addresses)
    output reg  [63:0]  m_address = 64'd0,
    output reg  [2:0]   m_burstcount = 3'd1,
    output wire [127:0] m_writedata,
    output wire [15:0]  m_byteenable,           // contiguous within a burst
    output wire         m_write,
    input  wire         m_waitrequest,
    output wire [31:0]  n_bursts, n_pixels, dbg // bursts written, pixels taken from the FIFOs
);
    // ------------------------------------------------------------------
    // chunk table (bus address of each 1 MiB chunk)
    // ------------------------------------------------------------------
    reg  [63:0] tbl [0:7];
    reg  [2:0]  sset = 3'd0, sclr = 3'd0;
    integer     t;
    initial for (t = 0; t < 8; t = t + 1) tbl[t] = 64'd0;
    always @(posedge clk) begin
        sset <= {sset[1:0], tbl_set[4]};
        sclr <= {sclr[1:0], clr};
        if (sset[2] ^ sset[1]) tbl[tbl_set[2:0]] <= {tbl_hi, tbl_lo};
    end

    // ------------------------------------------------------------------
    // merge: alternate between the sources when both have pixels; a head
    // register (r) and a skid register (s) keep the FIFO read enables free
    // of the combiner's decision (the clock is 250 MHz)
    // ------------------------------------------------------------------
    reg         last_b = 1'b0;                              // the previous pixel came from source B
    reg         r_v = 1'b0, s_v = 1'b0;
    reg  [20:0] r_idx = 21'd0, s_idx = 21'd0;
    reg  [23:0] r_rgb = 24'd0, s_rgb = 24'd0;
    wire        take;                                       // the combiner consumes the head register this cycle
    wire        sel_b = b_v && (!a_v || !last_b);
    wire        pop = (a_v || b_v) && !s_v;                 // one pixel leaves a FIFO
    assign a_pop = pop && !sel_b;
    assign b_pop = pop && sel_b;
    wire [20:0] f_idx = sel_b ? b_idx : a_idx;
    wire [23:0] f_rgb = sel_b ? b_rgb : a_rgb;
    always @(posedge clk) begin
        if (pop) last_b <= sel_b;
        if (pop && r_v && !take) begin                      // head occupied and not moving: park the pixel
            s_v <= 1'b1;
            s_idx <= f_idx;
            s_rgb <= f_rgb;
        end
        else if (pop) begin
            r_v <= 1'b1;
            r_idx <= f_idx;
            r_rgb <= f_rgb;
        end
        else if (take) begin                                // no new pixel: the parked one moves up
            r_v <= s_v;
            r_idx <= s_idx;
            r_rgb <= s_rgb;
            s_v <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // write combiner: the open line
    // ------------------------------------------------------------------
    reg          cur_v = 1'b0;
    reg  [16:0]  cur_line = 17'd0;                          // word number / 16
    reg  [3:0]   cur_first = 4'd0, cur_last = 4'd0;         // the run of pixels held, first..last
    reg  [511:0] cur_d = 512'd0;
    reg  [7:0]   idle = 8'd0;
    reg          o_v = 1'b0;                                // output stage (a line being written)
    wire [31:0]  in_word = {8'h00, r_rgb};                    // memory bytes B, G, R, 0 (V4L2 XBGR32)
    wire [3:0]   in_pix = r_idx[3:0];
    wire         same  = cur_v && (r_idx[20:4] == cur_line);
    wire         merge = same && (in_pix >= cur_first) && ({1'b0, in_pix} <= {1'b0, cur_last} + 5'd1);
    wire         flush_new = r_v && cur_v && !merge;        // the head pixel does not fit: flush, then open a new line
    wire         flush_idle = cur_v && !r_v && (idle == 8'hFF);
    wire         flush = (flush_new || flush_idle) && !o_v;
    assign       take = r_v && (!cur_v || merge || !o_v);

    // ------------------------------------------------------------------
    // output stage and Avalon-MM master. While the stage is free it follows the open line, so a flush only has
    // to set o_v; then one cycle for the chunk address (ST_BASE), one for the sum (ST_ADDR), then the beats.
    // ------------------------------------------------------------------
    localparam [1:0] ST_BASE = 2'd0, ST_ADDR = 2'd1, ST_BEAT = 2'd2;
    reg  [1:0]   ost = ST_BASE;
    reg  [3:0]   o_first = 4'd0, o_last = 4'd0;
    reg  [511:0] o_d = 512'd0;
    reg  [1:0]   beat = 2'd0;                               // the beat on the bus
    reg  [22:0]  o_off = 23'd0;                             // byte offset of the first beat in the framebuffer
    reg  [63:0]  base = 64'd0;                              // bus address of its chunk
    wire [1:0]   o_lb = o_last[3:2];
    wire [1:0]   nbeat = beat + 2'd1;
    // data and byte enables of beat b
    function [15:0] beat_be; input [1:0] b; input [3:0] first; input [3:0] last; integer p; begin
        for (p = 0; p < 4; p = p + 1) beat_be[4*p +: 4] = {4{({b, p[1:0]} >= first) && ({b, p[1:0]} <= last)}};
    end endfunction
    reg          m_wr = 1'b0;
    reg  [127:0] m_wd = 128'd0;
    reg  [15:0]  m_be = 16'd0;
    assign       m_write = m_wr;
    assign       m_writedata = m_wd;
    assign       m_byteenable = m_be;

    reg  [31:0] c_bursts = 32'd0, c_pixels = 32'd0;
    always @(posedge clk) begin
        // combiner
        if (take) begin
            c_pixels <= c_pixels + 32'd1;
            idle <= 8'd0;
            cur_d[32*in_pix +: 32] <= in_word;
            if (cur_v && merge) begin
                if (in_pix > cur_last) cur_last <= in_pix;
            end
            else begin
                cur_v <= 1'b1;
                cur_line <= r_idx[20:4];
                cur_first <= in_pix;
                cur_last <= in_pix;
            end
        end
        else begin
            if (idle != 8'hFF) idle <= idle + 8'd1;
            if (flush_idle && !o_v) cur_v <= 1'b0;
        end
        // output stage
        if (!o_v) begin
            o_v <= flush;
            ost <= ST_BASE;
            o_first <= cur_first;
            o_last <= cur_last;
            o_d <= cur_d;
            beat <= cur_first[3:2];
            o_off <= {cur_line, cur_first[3:2], 4'd0};
            m_burstcount <= {1'b0, cur_last[3:2]} - {1'b0, cur_first[3:2]} + 3'd1;
        end
        else case (ost)
            ST_BASE: begin
                base <= tbl[o_off[22:20]];
                ost <= ST_ADDR;
            end
            ST_ADDR: begin
                m_address <= base + {44'd0, o_off[19:0]};
                m_wd <= o_d[128*beat +: 128];
                m_be <= beat_be(beat, o_first, o_last);
                m_wr <= 1'b1;
                ost <= ST_BEAT;
            end
            default: if (!m_waitrequest) begin
                beat <= nbeat;
                m_wd <= o_d[128*nbeat +: 128];
                m_be <= beat_be(nbeat, o_first, o_last);
                if (beat == o_lb) begin
                    o_v <= 1'b0;
                    m_wr <= 1'b0;
                    c_bursts <= c_bursts + 32'd1;
                end
            end
        endcase
        if (sclr[2] ^ sclr[1]) begin
            c_bursts <= 32'd0;
            c_pixels <= 32'd0;
        end
    end
    assign n_bursts = c_bursts;
    assign n_pixels = c_pixels;
    assign dbg = {idle, 4'd0, cur_first, cur_last, 3'd0, cur_v, 3'd0, o_v, 2'd0, ost, 2'd0, beat};
endmodule
