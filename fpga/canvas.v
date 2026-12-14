// SPDX-License-Identifier: MIT
// =====================================================================================================================
// canvas.v - the canvas in block RAM on the card, and its scan-out into the host framebuffer
//
// This is the back end that holds the 40G line rate for any pixel order: a pixel costs one RAM write in the receive
// clock (161 M pixels/s, more than the 59.5 M minimum-size frames per second of the link), the last write to a
// position wins, and the PCIe link only carries the scan-out: the whole canvas, over and over, in 256-byte writes
// (about 77 passes per second, 640 MB/s, independent of the pixel traffic).
//
// Position in the datapath:
//   pxrx / test generator --px_idx--> A --+
//   tcpeng --px_in (FIFO into rclk)--> B --+--> write port --> canvas_ram (1920 x 1080 pixels x 24 bit)
//   clear sweep ---------------------------+                        |  read port (tclk), one pixel per clock
//                                tcpeng "PX x y" --> read-back (takes one read cycle from the scan) --> colour
//                                scan: 4 pixels -> 128-bit word -> [dual-clock FIFO] -> bursts of 16 words on
//                                hip.txs (coreclk) -> host framebuffer
//
// The RAM holds 2073600 pixels of 24 bits, {R, G, B}, addressed by the pixel's word number x + y * width. 24 bits
// match no M20K word width, and an M20K has too few byte-enable lanes to share words between pixels, so the pixel
// is split over two RAMs with the same address: 20 bits in 1024 x 20 blocks and 4 bits in 8192 x 2 blocks
// (2025 + 508 M20Ks, almost all the device has).
// The scan-out expands a pixel to the host's B, G, R, 0 bytes. The first word of a pass carries a start flag
// through the FIFO, so the two sides cannot lose step. A read-back may return the colour from before a write that
// is still in the pipeline.
// =====================================================================================================================

// ---------------------------------------------------------------------------------------------------------------------
// canvas_ram - 2073600 x 24 bit simple dual-port RAM, dual clock: 64 blocks of 32768 pixels (the last one holds
// 9216), each a 20-bit and a 4-bit altsyncram, with registered fan-out on both sides and a two-stage output
// multiplexer.
//
//   write: common register -> register per block -> RAM (registered inputs)
//   read:  common register -> address register per block -> RAM (registered address and output) -> register per
//          block -> 8:1 -> 8:1                                           (7 clocks from re to rv)
// ---------------------------------------------------------------------------------------------------------------------
module canvas_ram #(parameter TW = 2) (
    input  wire        wclk,
    input  wire        we,
    input  wire [20:0] wa,
    input  wire [23:0] wd,
    input  wire        rclk,
    input  wire        re,                      // a read: ra and rtag are valid
    input  wire [20:0] ra,
    input  wire [TW-1:0] rtag,                  // travels with the read
    output reg         rv = 1'b0,               // the read's data
    output reg  [23:0] rd = 24'd0,
    output reg  [TW-1:0] rtago = 0
);
    localparam NB = 64;                         // blocks
    localparam LAST = 9216;                     // pixels in the last block (2073600 - 63 * 32768)
    // write side: common stage
    reg         we1 = 1'b0;
    reg  [20:0] wa1 = 21'd0;
    reg  [23:0] wd1 = 24'd0;
    always @(posedge wclk) begin
        we1 <= we;
        wa1 <= wa;
        wd1 <= wd;
    end
    // read side: valid / tag / block select travel along the data
    reg  [5:0]  vp = 6'd0;                      // stages 1..6
    reg  [TW-1:0] tp [0:5];
    reg  [20:0] ra1 = 21'd0;
    reg  [5:0]  s2 = 6'd0, s3 = 6'd0, s4 = 6'd0, s5 = 6'd0;
    reg  [2:0]  s6 = 3'd0;
    wire [NB*24-1:0] q5;                        // per-block output registers
    reg  [8*24-1:0]  g6 = 192'd0;               // first multiplexer stage
    integer     k;
    initial for (k = 0; k < 6; k = k + 1) tp[k] = 0;
    always @(posedge rclk) begin
        vp <= {vp[4:0], re};
        tp[0] <= rtag;
        for (k = 1; k < 6; k = k + 1) tp[k] <= tp[k-1];
        ra1 <= ra;
        s2 <= ra1[20:15];
        s3 <= s2;
        s4 <= s3;
        s5 <= s4;
        s6 <= s5[5:3];
        for (k = 0; k < 8; k = k + 1) g6[24*k +: 24] <= q5[24*(8*k + s5[2:0]) +: 24];
        rv <= vp[5];
        rtago <= tp[5];
        rd <= g6[24*s6 +: 24];
    end
    genvar b;
    generate for (b = 0; b < NB; b = b + 1) begin : blk
        localparam NW = (b == NB - 1) ? LAST : 32768;
        localparam AW = (b == NB - 1) ? 14 : 15;       // address bits of this block
        reg         we2 = 1'b0;
        reg  [14:0] wa2 = 15'd0, ra2 = 15'd0;
        reg  [23:0] wd2 = 24'd0, q5r = 24'd0;
        wire [23:0] q4;
        always @(posedge wclk) begin
            we2 <= we1 && (wa1[20:15] == b);
            wa2 <= wa1[14:0];
            wd2 <= wd1;
        end
        always @(posedge rclk) begin
            ra2 <= ra1[14:0];
            q5r <= q4;
        end
        // low 20 bits: 1024 x 20 mode (32 M20Ks per full block)
        altsyncram #(.operation_mode("DUAL_PORT"), .width_a(20), .widthad_a(AW), .numwords_a(NW), .width_b(20), .widthad_b(AW), .numwords_b(NW),
                     .address_reg_b("CLOCK1"), .outdata_reg_b("CLOCK1"), .ram_block_type("M20K"), .intended_device_family("Arria 10"),
                     .read_during_write_mode_mixed_ports("DONT_CARE"), .power_up_uninitialized("FALSE"), .lpm_type("altsyncram"), .maximum_depth(1024))
        lo (.clock0(wclk), .wren_a(we2), .address_a(wa2[AW-1:0]), .data_a(wd2[19:0]), .clock1(rclk), .address_b(ra2[AW-1:0]), .q_b(q4[19:0]),
            .aclr0(1'b0), .aclr1(1'b0), .addressstall_a(1'b0), .addressstall_b(1'b0), .byteena_a(1'b1), .byteena_b(1'b1), .clocken0(1'b1), .clocken1(1'b1),
            .clocken2(1'b1), .clocken3(1'b1), .data_b({20{1'b1}}), .eccstatus(), .q_a(), .rden_a(1'b1), .rden_b(1'b1), .wren_b(1'b0));
        // high 4 bits: 8192 x 2 mode (8 M20Ks per full block)
        altsyncram #(.operation_mode("DUAL_PORT"), .width_a(4), .widthad_a(AW), .numwords_a(NW), .width_b(4), .widthad_b(AW), .numwords_b(NW),
                     .address_reg_b("CLOCK1"), .outdata_reg_b("CLOCK1"), .ram_block_type("M20K"), .intended_device_family("Arria 10"),
                     .read_during_write_mode_mixed_ports("DONT_CARE"), .power_up_uninitialized("FALSE"), .lpm_type("altsyncram"), .maximum_depth(8192))
        hi (.clock0(wclk), .wren_a(we2), .address_a(wa2[AW-1:0]), .data_a(wd2[23:20]), .clock1(rclk), .address_b(ra2[AW-1:0]), .q_b(q4[23:20]),
            .aclr0(1'b0), .aclr1(1'b0), .addressstall_a(1'b0), .addressstall_b(1'b0), .byteena_a(1'b1), .byteena_b(1'b1), .clocken0(1'b1), .clocken1(1'b1),
            .clocken2(1'b1), .clocken3(1'b1), .data_b({4{1'b1}}), .eccstatus(), .q_a(), .rden_a(1'b1), .rden_b(1'b1), .wren_b(1'b0));
        assign q5[24*b +: 24] = q5r;
    end endgenerate
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// canvas - write port arbitration, clear sweep, scan-out, read-back
// ---------------------------------------------------------------------------------------------------------------------
module canvas (
    // write side (receive clock)
    input  wire         wclk,
    input  wire         pclr,                   // counter clear (toggle)
    input  wire         clear,                  // canvas clear (toggle): a sweep writes black everywhere (13 ms)
    input  wire         a_v,                    // source A: a pixel every cycle at most, never waits
    input  wire [20:0]  a_idx,
    input  wire [23:0]  a_rgb,
    input  wire         b_v,                    // source B: show-ahead FIFO, served in cycles without an A pixel
    input  wire [20:0]  b_idx,
    input  wire [23:0]  b_rgb,
    output wire         b_pop,
    // scan side (transmit clock)
    input  wire         sclk,
    input  wire         arst,                   // FIFO clear (level)
    input  wire         rb_req,                 // read-back: one-cycle pulse with the word number (one request at a time)
    input  wire [20:0]  rb_idx,
    output reg          rb_v = 1'b0,            // its answer, 9 clocks later
    output reg  [23:0]  rb_rgb = 24'd0,
    // PCIe side (application clock)
    input  wire         clk,
    input  wire         on,                     // write into the host framebuffer (driver's table valid and writer enabled)
    input  wire [31:0]  tbl_lo, tbl_hi,         // chunk table write, as in fbwr
    input  wire [4:0]   tbl_set,
    output reg  [63:0]  m_address = 64'd0,
    output wire [5:0]   m_burstcount,
    output wire [127:0] m_writedata,
    output wire [15:0]  m_byteenable,
    output wire         m_write,
    input  wire         m_waitrequest,
    output wire [31:0]  n_pixels, n_bursts, n_frames    // pixels written into the canvas, PCIe bursts, completed passes
);
    localparam [20:0] NPIX = 21'd2073600;       // pixels the canvas holds

    // ------------------------------------------------------------------
    // write port: clear sweep > A > B
    // ------------------------------------------------------------------
    reg  [2:0]  sclear = 3'd0, sclr_w = 3'd0;
    reg         clearing = 1'b0;
    reg  [20:0] clr_a = 21'd0;
    reg         we = 1'b0;
    reg  [20:0] wa = 21'd0;
    reg  [23:0] wd = 24'd0;
    reg  [31:0] c_pixels = 32'd0;
    wire        w_a = a_v && (a_idx < NPIX);
    wire        w_b = b_v && !a_v && !clearing;
    assign b_pop = w_b;
    always @(posedge wclk) begin
        sclear <= {sclear[1:0], clear};
        sclr_w <= {sclr_w[1:0], pclr};
        if (sclear[2] ^ sclear[1]) begin
            clearing <= 1'b1;
            clr_a <= 21'd0;
        end
        else if (clearing) begin
            clr_a <= clr_a + 21'd1;
            if (clr_a == NPIX - 21'd1) clearing <= 1'b0;
        end
        we <= clearing || w_a || (w_b && b_idx < NPIX);
        wa <= clearing ? clr_a : a_v ? a_idx : b_idx;
        wd <= clearing ? 24'd0 : a_v ? a_rgb : b_rgb;
        if (!clearing && (w_a || (w_b && b_idx < NPIX))) c_pixels <= c_pixels + 32'd1;
        if (sclr_w[2] ^ sclr_w[1]) c_pixels <= 32'd0;
    end

    // ------------------------------------------------------------------
    // read port (sclk): the scan reads one pixel per clock while the FIFO has room; a read-back takes one cycle
    // ------------------------------------------------------------------
    wire        rv;
    wire [1:0]  rtag;                           // {read-back, first pixel of a pass}
    wire [23:0] rd;
    reg  [20:0] ridx = 21'd0;                   // pixel the scan reads next
    wire [8:0]  wused;
    reg         room = 1'b0;                    // registered: a few reads are in flight, 64 words of margin
    reg         pend = 1'b0;                    // a read-back is waiting for its cycle
    reg  [20:0] pidx = 21'd0;
    wire        scan_re = room && !pend;
    canvas_ram #(.TW(2)) ram (.wclk(wclk), .we(we), .wa(wa), .wd(wd), .rclk(sclk), .re(scan_re || pend), .ra(pend ? pidx : ridx),
                              .rtag(pend ? 2'b10 : {1'b0, ridx == 21'd0}), .rv(rv), .rd(rd), .rtago(rtag));
    wire [31:0] px = {8'h00, rd};               // bytes B, G, R, 0
    wire        sv = rv && !rtag[1];            // a scan pixel
    reg  [95:0] acc = 96'd0;
    reg  [1:0]  an = 2'd0;
    reg         asof = 1'b0, fw = 1'b0;
    reg  [128:0] fd = 129'd0;
    always @(posedge sclk) begin
        room <= (wused < 9'd448);
        if (scan_re) ridx <= (ridx == NPIX - 21'd1) ? 21'd0 : ridx + 21'd1;
        // read-back
        if (rb_req) begin
            pend <= 1'b1;
            pidx <= rb_idx;
        end
        else pend <= 1'b0;                      // the pending read was issued this cycle
        rb_v <= rv && rtag[1];
        if (rv && rtag[1]) rb_rgb <= rd;
        // four pixels per FIFO word
        fw <= 1'b0;
        if (sv) begin
            if (rtag[0]) begin                  // first pixel of a pass: restart the word
                acc[31:0] <= px;
                an <= 2'd1;
                asof <= 1'b1;
            end
            else begin
                acc[32*an +: 32] <= px;
                an <= an + 2'd1;
                if (an == 2'd3) begin
                    fd <= {asof, px, acc};
                    fw <= 1'b1;
                    asof <= 1'b0;
                end
            end
        end
    end
    wire         rempty;
    wire [8:0]   rused;
    wire [128:0] q;
    wire         fetch;                         // a word moves from the FIFO into the burst pipeline
    dcfifo #(.lpm_width(129), .lpm_numwords(512), .lpm_widthu(9), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    f (.data(fd), .wrreq(fw), .wrclk(sclk), .rdreq(fetch), .rdclk(clk), .q(q), .rdempty(rempty), .wrfull(), .wrusedw(wused), .rdusedw(rused),
       .aclr(arst), .eccstatus(), .rdfull(), .wrempty());

    // ------------------------------------------------------------------
    // PCIe side: chunk table, bursts of 16 words (256 bytes).
    // A burst starts when 16 words are waiting: SOF (a pass starts: offset 0), BASE (chunk address), ADDR (sum),
    // then BEAT. In BEAT the words pass through an output register and a skid register, so neither the FIFO's
    // read enable nor the beat data depend combinationally on waitrequest.
    // ------------------------------------------------------------------
    reg  [63:0] tbl [0:7];
    reg  [2:0]  sset = 3'd0, sclr = 3'd0;
    reg  [1:0]  son = 2'd0;
    integer     t;
    initial for (t = 0; t < 8; t = t + 1) tbl[t] = 64'd0;
    localparam [2:0] S_IDLE = 3'd0, S_SOF = 3'd1, S_BASE = 3'd2, S_ADDR = 3'd3, S_BEAT = 3'd4;
    reg  [2:0]   st = S_IDLE;
    reg          avail = 1'b0;                  // enough words in the FIFO for a burst (registered, with margin)
    reg  [22:0]  off = 23'd0;                   // byte offset of the next burst in the framebuffer
    reg  [63:0]  base = 64'd0;
    reg  [4:0]   tofetch = 5'd0, left = 5'd0;   // words still to take from the FIFO / beats still to be accepted
    reg          m_wr = 1'b0, sk_v = 1'b0;
    reg  [127:0] m_wd = 128'd0, sk = 128'd0;
    reg  [31:0]  c_bursts = 32'd0, c_frames = 32'd0;
    wire         accept = m_wr && !m_waitrequest;
    assign fetch = (st == S_BEAT) && (tofetch != 5'd0) && !sk_v && !rempty;
    assign m_burstcount = 6'd16;
    assign m_writedata = m_wd;
    assign m_byteenable = 16'hFFFF;
    assign m_write = m_wr;
    always @(posedge clk) begin
        sset <= {sset[1:0], tbl_set[4]};
        sclr <= {sclr[1:0], pclr};
        son <= {son[0], on};
        if (sset[2] ^ sset[1]) tbl[tbl_set[2:0]] <= {tbl_hi, tbl_lo};
        avail <= (rused >= 9'd24);
        if (fetch) tofetch <= tofetch - 5'd1;
        // output register and skid register
        if (!m_wr || accept) begin
            if (sk_v) begin
                m_wd <= sk;
                sk_v <= 1'b0;
                m_wr <= 1'b1;
            end
            else if (fetch) begin
                m_wd <= q[127:0];
                m_wr <= 1'b1;
            end
            else m_wr <= 1'b0;
        end
        else if (fetch) begin
            sk <= q[127:0];
            sk_v <= 1'b1;
        end
        case (st)
            S_IDLE: if (avail && son[1]) st <= S_SOF;
            S_SOF: begin                        // the head word starts a pass: back to offset 0
                if (q[128]) begin
                    off <= 23'd0;
                    c_frames <= c_frames + 32'd1;
                end
                st <= S_BASE;
            end
            S_BASE: begin
                base <= tbl[off[22:20]];
                st <= S_ADDR;
            end
            S_ADDR: begin
                m_address <= base + {44'd0, off[19:0]};
                tofetch <= 5'd16;
                left <= 5'd16;
                st <= S_BEAT;
            end
            S_BEAT: if (accept) begin
                left <= left - 5'd1;
                if (left == 5'd1) begin
                    off <= off + 23'd256;
                    c_bursts <= c_bursts + 32'd1;
                    st <= S_IDLE;
                end
            end
            default: st <= S_IDLE;
        endcase
        if (sclr[2] ^ sclr[1]) begin
            c_bursts <= 32'd0;
            c_frames <= 32'd0;
        end
    end
    assign n_pixels = c_pixels;
    assign n_bursts = c_bursts;
    assign n_frames = c_frames;
endmodule
