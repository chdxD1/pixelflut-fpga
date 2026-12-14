// SPDX-License-Identifier: MIT
// =====================================================================================================================
// canvas_log.v - the canvas in the card's DDR4 memory, written through per-region logs, and its scan-out into the
// host framebuffer
//
// DDR4 takes about 80 M writes per second at random addresses (every one opens another row), but 254 M words per
// second in address order, and one word holds 15 or 16 pixels. So pixels are not written where they belong when
// they arrive. They are appended to a log, and the logs are replayed into the canvas a region at a time:
//
//   pxrx / test generator --px_in A (FIFO)--+                         (everything here runs in the memory's user clock)
//   tcpeng ---------------px_in B (FIFO)----+--> pixel stage
//        --> ingest: the canvas is cut into 127 regions of 16384 pixels (1024 memory words). Each region collects
//            its pixels as entries {position in the region, colour}; 15 entries are one memory word, which is
//            appended to the region's log in DDR4 (a ring of 2^LOGW words). A sweeper also appends the unfinished
//            word of every region about once per millisecond.
//        --> apply: a region is due when its log holds THRESH words, or anything at all for longer than an epoch
//            (2^EPOCHW clocks). The engine reads the due region's log in address order and replays it, one entry
//            per clock, into a staging RAM the size of one region (16 lanes x 1024 words, with a "written" bit per
//            pixel); the last entry for a position wins, as it would on the wire. Then the words that were written
//            go to the canvas, with byte enables for the pixels that changed.
//   canvas (129600 words, 16 pixels each, as before) --> scan: bursts of 16 words --> scan FIFO --> canvas_pcie
//                                                    --> read-back for "PX x y"
//
// One DDR4 write now carries 15 pixels, and all canvas writes are in address order, so the memory is no longer the
// limit: the ingest and the replay take one pixel per clock each (267 M pixels per second). The price is delay: a
// pixel reaches the canvas when its region is next replayed, at the latest about two epochs after it arrived, and
// a read-back can be that old.
//
// Memory layout: canvas word w at address w (pixel p = bytes B, G, R, 0 at bit 32 * (p % 16) of word p / 16, the
// host's format); the log of region r at {2'b01, r, pointer}. A log word is 15 entries of 38 bits
// {position[13:0], R, G, B} from bit 0, and the number of valid entries in bits 573:570.
//
// Requests to the controller, in priority order: clear sweep, read-back, scan burst, log append, log read burst,
// canvas write of the apply engine. One read (burst) is outstanding at a time, so read data needs no tag. A request
// is formed in the q_ registers and moves into the output registers, or into a queue of two when the controller is
// not ready; only that last step sees amm_ready.
//
// Clear (after calibration, and on request): the ingest pauses, every log is emptied (head = tail), the canvas is
// overwritten with zeros, then everything resumes.
//
// Without calibration the memory side does nothing: pixels pile up in the FIFOs and are dropped there (counted),
// a read-back is answered black after a timeout, the host keeps its last picture.
// =====================================================================================================================

// ---------------------------------------------------------------------------------------------------------------------
// canvas_log
// ---------------------------------------------------------------------------------------------------------------------
module canvas_log #(
    parameter SCAN_PERIOD = 440,                // user clocks between scan reads: 266.67 MHz / 440 / 8100 reads = 74.8 passes/s
    parameter LOGW = 16,                        // log2 of the words in one region's log
    parameter THRESH = 256,                     // log words that make a region due at once
    parameter EPOCHW = 20                       // log2 of the clocks after which a region with any log is due (3.9 ms)
) (
    // pixel sources: show-ahead FIFOs read in uclk (px_in); A has priority
    input  wire         a_v,
    input  wire [20:0]  a_idx,
    input  wire [23:0]  a_rgb,
    output wire         a_pop,
    input  wire         b_v,
    input  wire [20:0]  b_idx,
    input  wire [23:0]  b_rgb,
    output wire         b_pop,
    input  wire         pclr,                   // counter clear (toggle)
    input  wire         clear,                  // canvas clear (toggle)
    // read-back (transmit clock)
    input  wire         sclk,
    input  wire         rb_req,                 // one-cycle pulse with the word number (one request at a time)
    input  wire [20:0]  rb_idx,
    output reg          rb_v = 1'b0,            // its answer
    output reg  [23:0]  rb_rgb = 24'd0,
    // PCIe side (application clock)
    input  wire         clk,
    input  wire         on,                     // write into the host framebuffer (driver's table valid and writer enabled)
    input  wire [31:0]  tbl_lo, tbl_hi,         // chunk table write (see canvas_pcie)
    input  wire [4:0]   tbl_set,
    output wire [63:0]  m_address,
    output wire [5:0]   m_burstcount,
    output wire [127:0] m_writedata,
    output wire [15:0]  m_byteenable,
    output wire         m_write,
    input  wire         m_waitrequest,
    output wire [31:0]  n_pixels, n_bursts, n_frames,   // pixels taken into the logs, PCIe bursts, completed passes
    output wire [31:0]  n_ldrop,                // pixels dropped because their region's log was full
    // DDR4: EMIF user clock domain, Avalon-MM master to the hard controller
    input  wire         cal_ok,                 // calibration succeeded (asynchronous)
    input  wire         uclk,
    input  wire         urst_n,                 // asynchronous assertion, released in uclk
    input  wire         amm_ready,
    output reg          amm_read = 1'b0,
    output reg          amm_write = 1'b0,
    output reg  [24:0]  amm_address = 25'd0,    // word address
    input  wire [575:0] amm_readdata,
    output reg  [575:0] amm_writedata = 576'd0,
    output reg  [6:0]   amm_burstcount = 7'd1,
    output wire [71:0]  amm_byteenable,
    input  wire         amm_readdatavalid
);
    localparam [16:0] NWORD = 17'd129600;       // memory words the canvas holds (16 pixels each)
    localparam [6:0]  SCAN_BURST = 7'd16;       // words per scan read
    localparam [20:0] NPIX = 21'd2073600;       // pixels the canvas holds
    localparam [6:0]  LASTR = 7'd126;           // last region (it holds 576 words)
    localparam [4:0]  LOG_BURST = 5'd16;        // words per log read

    // ------------------------------------------------------------------
    // synchronisers, start-up
    // ------------------------------------------------------------------
    reg  [1:0]  sync_cal = 2'd0;
    reg  [2:0]  sync_clear = 3'd0, sync_pclr = 3'd0, sync_rbreq = 3'd0;
    reg  [3:0]  boot = 4'd0;                    // a few clocks after calibration before the first request
    wire        run = &boot;
    always @(posedge uclk or negedge urst_n) begin
        if (!urst_n) begin
            sync_cal <= 2'd0;
            boot     <= 4'd0;
        end else begin
            sync_cal <= {sync_cal[0], cal_ok};
            if (!sync_cal[1])
                boot <= 4'd0;
            else if (!run)
                boot <= boot + 4'd1;
        end
    end

    // ------------------------------------------------------------------
    // pixel stage (A before B), one register behind the FIFOs; a pixel beyond the canvas is taken from its FIFO and
    // goes no further
    // ------------------------------------------------------------------
    reg         p_v = 1'b0;
    reg  [20:0] p_idx = 21'd0;
    reg  [23:0] p_rgb = 24'd0;
    wire        p_take;                         // the staged pixel goes into its region's word
    wire        p_load = !p_v || p_take;
    assign a_pop = p_load && run && a_v;
    assign b_pop = p_load && run && !a_v && b_v;
    always @(posedge uclk or negedge urst_n) begin
        if (!urst_n)
            p_v <= 1'b0;
        else if (p_load)
            p_v <= run && (a_v ? (a_idx < NPIX) : (b_v && b_idx < NPIX));
    end
    always @(posedge uclk) begin
        if (p_load) begin
            p_idx <= a_v ? a_idx : b_idx;
            p_rgb <= a_v ? a_rgb : b_rgb;
        end
    end

    // ------------------------------------------------------------------
    // ingest: per region a word of up to 15 entries (one small RAM per entry position, a fill count per region);
    // the 15th entry, or the sweeper, sends the word to the append FIFO
    // ------------------------------------------------------------------
    (* ramstyle = "MLAB, no_rw_check" *) reg [3:0] cnt [0:127];     // entries collected per region
    integer     ci;
    initial for (ci = 0; ci < 128; ci = ci + 1) cnt[ci] = 4'd0;
    reg         ing_hold = 1'b1;                // the clear sequence stops the ingest
    reg         clr_cnt = 1'b0;                 // the clear sequence is zeroing cnt[clr_i]
    reg  [6:0]  clr_i = 7'd0;
    reg  [10:0] sw_t = 11'd1;                   // sweeper: counts 2047 clocks, then the next region's unfinished word is sent
    reg  [6:0]  sw_b = 7'd0;
    reg         af_afull = 1'b0;                // the append FIFO is nearly full (a clock late; it has room for that)
    reg         sw_turn = 1'b0;                 // it is the sweeper's clock
    wire [6:0]  ib = clr_cnt ? clr_i : sw_turn ? sw_b : p_idx[20:14];
    wire [3:0]  ic = cnt[ib];
    wire        ing_ok = run && !ing_hold && !af_afull;
    wire        ing_take = p_v && ing_ok && !sw_turn;
    wire        sw_flush = sw_turn && ing_ok && (ic != 4'd0);
    wire [37:0] ing_e = {p_idx[13:0], p_rgb};
    assign      p_take = ing_take;
    reg         f_v = 1'b0;                     // a word leaves: its region, entries, and the entry written this very clock
    reg  [6:0]  f_b = 7'd0;
    reg  [3:0]  f_n = 4'd0;
    reg         f_full = 1'b0;
    reg  [37:0] f_last = 38'd0;
    reg  [31:0] c_pixels = 32'd0, c_ldrop = 32'd0;
    wire [569:0] slot_q;                        // the region's 15 entries (read every clock)
    genvar s;
    generate for (s = 0; s < 15; s = s + 1) begin : g_slot
        ram_sdp #(.DW(38), .AW(7)) m (.clk(uclk), .we(ing_take && ic == s), .wa(ib), .wd(ing_e), .re(1'b1), .ra(ib), .q(slot_q[38*s +: 38]));
    end endgenerate
    always @(posedge uclk) begin
        if (clr_cnt)
            cnt[ib] <= 4'd0;
        else if (ing_take)
            cnt[ib] <= (ic == 4'd14) ? 4'd0 : ic + 4'd1;
        else if (sw_flush)
            cnt[ib] <= 4'd0;
        f_v    <= (ing_take && ic == 4'd14) || sw_flush;
        f_b    <= ib;
        f_n    <= sw_flush ? ic : 4'd15;
        f_full <= !sw_turn;
        f_last <= ing_e;
        // the sweeper visits one region every 2048 clocks: all 127 in about a millisecond
        if (!sw_turn) begin
            sw_t <= sw_t + 11'd1;
            if (&sw_t)
                sw_turn <= 1'b1;
        end else if (ing_ok) begin
            sw_turn <= 1'b0;
            sw_t <= 11'd1;
            sw_b <= (sw_b == LASTR) ? 7'd0 : sw_b + 7'd1;
        end
        if (ing_take)
            c_pixels <= c_pixels + 32'd1;
        sync_pclr <= {sync_pclr[1:0], pclr};
        if (sync_pclr[2] ^ sync_pclr[1])
            c_pixels <= 32'd0;
    end
    assign n_pixels = c_pixels;
    assign n_ldrop = c_ldrop;
    // the word as it goes into the log: entry 14 comes from f_last when it was written in the same clock as the read
    wire [575:0] f_word = {2'b00, f_n, f_full ? f_last : slot_q[569:532], slot_q[531:0]};
    wire         af_v, af_pop;
    wire [582:0] af_q;
    wire [5:0]   af_used;
    fifo_ft #(.DW(583), .AW(5)) af (.clk(uclk), .clr(!run), .wr(f_v), .wd({f_b, f_word}), .used(af_used), .v(af_v), .q(af_q), .pop(af_pop));
    always @(posedge uclk) af_afull <= (af_used >= 6'd20);
    wire [6:0]   af_b = af_q[582:576];

    // ------------------------------------------------------------------
    // log pointers per region: tail (next word to append) and head (next word to replay)
    // ------------------------------------------------------------------
    (* ramstyle = "MLAB, no_rw_check" *) reg [LOGW-1:0] tailm [0:127];
    (* ramstyle = "MLAB, no_rw_check" *) reg [LOGW-1:0] headm [0:127];
    initial for (ci = 0; ci < 128; ci = ci + 1) begin
        tailm[ci] = {LOGW{1'b0}};
        headm[ci] = {LOGW{1'b0}};
    end
    // append side: the pointers of the region at the head of the append FIFO, read a clock ahead (af_ok: the head
    // has stood for a clock, so the registers belong to it and include the append before)
    reg  [LOGW-1:0] at = 0, ah = 0;
    reg             af_ok = 1'b0;
    always @(posedge uclk) begin
        at    <= tailm[af_b];
        ah    <= headm[af_b];
        af_ok <= af_v && !af_pop;
    end
    wire            log_full = (at + 1'b1 == ah);
    reg  [6:0]      sb = 7'd0;                  // region the apply engine looks at
    wire [6:0]      sx = clr_cnt ? clr_i : sb;
    wire [LOGW-1:0] st_ = tailm[sx];            // apply side
    wire [LOGW-1:0] sh_ = headm[sx];
    wire [LOGW-1:0] sfill = st_ - sh_;
    function [24:0] log_addr; input [6:0] r; input [LOGW-1:0] p; begin
        log_addr = {2'b01, r, 16'd0} | {{(25-LOGW){1'b0}}, p};
    end endfunction

    // ------------------------------------------------------------------
    // request multiplexer state
    // ------------------------------------------------------------------
    localparam [1:0] K_SCAN = 2'd0, K_RB = 2'd1, K_LOG = 2'd2;
    reg         clearing = 1'b0;                // the canvas is being overwritten with zeros
    reg  [16:0] clr_a = 17'd0;
    reg         rb_tog = 1'b0;                  // sclk: toggles per read-back request
    reg         rb_pend = 1'b0;                 // a read-back waits to be issued
    reg  [20:0] rb_idx_h = 21'd0;               // its pixel (sclk register, stands still while the request is open)
    reg  [16:0] sa = 17'd0;                     // next word of the scan
    reg  [16:0] sr = 17'd0;                     // scan word that comes back next
    reg         scan_go = 1'b0;                 // the scan FIFO has room for a burst
    reg  [11:0] scan_t = 12'd0;                 // clocks until the next scan read is due
    reg         scan_due = 1'b0;
    reg  [4:0]  rd_out = 5'd0;                  // read words still to come
    reg  [1:0]  rd_kind = K_SCAN;               // what the outstanding read is
    reg  [3:0]  rd_quiet = 4'd0;                // clocks since the last read word (FIFO levels are up to date at 15)
    reg         rd_idle = 1'b0;                 // no read outstanding and the last word is 15 clocks back

    // apply engine (declared here: the multiplexer uses its requests)
    localparam [2:0] A_CLR0 = 3'd0, A_CLR1 = 3'd1, A_CLR2 = 3'd2, A_SCAN = 3'd3, A_LOG = 3'd4, A_WB = 3'd5, A_DONE = 3'd6, A_LOOK = 3'd7;
    reg  [2:0]  as = A_CLR0;
    reg         clr_req = 1'b0;                 // a clear was requested
    reg         clr_ph = 1'b0;                  // second clock of a region in CLR1
    reg  [6:0]  vb = 7'd0;                      // region being replayed
    reg  [LOGW-1:0] vptr = 0, vend = 0;         // next log word to read, end of this replay
    reg  [LOGW-1:0] sc_h = 0, sc_t = 0, sc_f = 0;   // head, tail and fill of the region being looked at
    reg  [LOGW:0] issued = 0, applied = 0;      // log words requested / replayed
    reg  [4:0]  lr_len = 5'd0;                  // words of the next log read
    reg         lr_ok = 1'b0;
    wire [5:0]  lf_used;
    reg         lf_room = 1'b0;                 // the log FIFO has room for a burst (a clock late: reads are far apart)
    wire        lrd_want = (as == A_LOG) && lr_ok && (vptr != vend) && lf_room && (lr_len != 5'd0);
    reg         r_v = 1'b0;                     // a canvas word of the region waits to be written
    reg  [9:0]  r_a = 10'd0;
    reg  [383:0] r_d = 384'd0;                  // its 16 colours
    reg  [15:0] r_be = 16'd0;                   // the pixels that were written
    wire        r_take;

    // A request is formed in the q_ registers, then moves into the output registers, or into a queue of two
    // (kq0 first) when the controller is not ready
    reg         q_v = 1'b0;
    reg  [626:0] q_r = 627'd0;                  // {read, address, burst count, data, lane enables}
    reg  [626:0] kq0 = 627'd0, kq1 = 627'd0;
    reg  [1:0]  kc = 2'd0;
    reg  [17:0] o_be = 18'd0;
    wire        o_free  = !(amm_read || amm_write) || amm_ready;
    wire        free    = (kc == 2'd0);
    wire [626:0] o_next = (kc != 2'd0) ? kq0 : q_r;
    wire        o_nextv = (kc != 2'd0) || q_v;

    wire        do_clr  = run && clearing;
    wire        do_rb   = run && !clearing && rb_pend && rd_idle;
    wire        do_scan = run && !clearing && !rb_pend && scan_go && scan_due && rd_idle;
    wire        do_app  = run && !clearing && !do_rb && !do_scan && af_v && af_ok;
    wire        do_lrd  = run && !clearing && !rb_pend && !do_scan && !do_app && lrd_want && rd_idle;
    wire        do_wb   = run && !clearing && !do_rb && !do_scan && !do_app && r_v;         // (never while a log is read)
    assign      af_pop  = free && do_app;
    assign      r_take  = free && do_wb;

    genvar g;
    generate for (g = 0; g < 18; g = g + 1) begin : g_be
        assign amm_byteenable[4*g +: 4] = {4{o_be[g]}};
    end endgenerate
    // the 16 colours of a canvas word as memory data: bytes B, G, R, 0 per pixel
    wire [575:0] r_word;
    generate for (g = 0; g < 16; g = g + 1) begin : g_rw
        assign r_word[32*g +: 32] = {8'h00, r_d[24*g +: 24]};
    end endgenerate
    assign r_word[575:512] = 64'd0;

    always @(posedge uclk or negedge urst_n) begin
        if (!urst_n) begin
            amm_read   <= 1'b0;
            amm_write  <= 1'b0;
            q_v        <= 1'b0;
            kc         <= 2'd0;
            clearing   <= 1'b0;
            scan_due   <= 1'b0;
            scan_t     <= 12'd0;
            rb_pend    <= 1'b0;
            rd_out     <= 5'd0;
            rd_quiet   <= 4'd0;
            rd_idle    <= 1'b0;
            sync_clear <= 3'd0;
            sync_rbreq <= 3'd0;
            clr_req    <= 1'b0;
        end else begin
            sync_clear <= {sync_clear[1:0], clear};
            sync_rbreq <= {sync_rbreq[1:0], rb_tog};
            if (sync_clear[2] ^ sync_clear[1])
                clr_req <= 1'b1;
            if (as == A_CLR0)
                clr_req <= 1'b0;
            if (as == A_CLR1 && clr_ph && clr_i == LASTR) begin     // the logs are empty: now the canvas
                clearing <= 1'b1;
                clr_a    <= 17'd0;
            end
            if (sync_rbreq[2] ^ sync_rbreq[1])
                rb_pend <= 1'b1;

            // read data bookkeeping
            rd_idle <= (rd_out == 5'd0) && (rd_quiet >= 4'd14) && !amm_readdatavalid && !(free && (do_rb || do_scan || do_lrd));
            if (amm_readdatavalid) begin
                rd_out   <= rd_out - 5'd1;
                rd_quiet <= 4'd0;
            end else if (!(&rd_quiet))
                rd_quiet <= rd_quiet + 4'd1;

            // request stage -> output registers, or -> queue -> output registers
            q_v <= free && (do_clr || do_rb || do_scan || (do_app && !log_full) || do_lrd || do_wb);
            if (o_free) begin
                amm_write <= o_nextv && !o_next[626];
                amm_read  <= o_nextv && o_next[626];
                if (kc != 2'd0)
                    kc <= kc - 2'd1 + {1'b0, q_v};
            end else if (q_v)
                kc <= kc + 2'd1;

            if (free) begin
                if (do_clr) begin
                    clr_a <= clr_a + 17'd1;
                    if (clr_a == NWORD - 17'd1)
                        clearing <= 1'b0;
                end
                if (do_rb) begin
                    rb_pend <= 1'b0;
                    rd_out  <= 5'd1;
                    rd_kind <= K_RB;
                end
                if (do_scan) begin
                    rd_out   <= SCAN_BURST[4:0];
                    rd_kind  <= K_SCAN;
                    scan_due <= 1'b0;
                end
                if (do_lrd) begin
                    rd_out  <= lr_len;
                    rd_kind <= K_LOG;
                end
            end
            // scan pacing: the PCIe link would take four times what a 75 Hz picture needs
            if (scan_t == 12'd0) begin
                scan_t   <= SCAN_PERIOD - 1;
                scan_due <= 1'b1;
            end else
                scan_t <= scan_t - 12'd1;
        end
    end
    wire         fw;                            // a scan word goes into the scan FIFO
    always @(posedge uclk) begin
        if (fw)
            sr <= sr + 17'd1;
        if (o_free) begin
            {amm_address, amm_burstcount, amm_writedata, o_be} <= o_next[625:0];
            kq0 <= (kc == 2'd2) ? kq1 : q_r;                // the queue moves up; a new request goes behind what is left
            kq1 <= q_r;
        end else if (q_v) begin
            if (kc == 2'd0) kq0 <= q_r;
            else            kq1 <= q_r;
        end
        if (free) begin
            if (do_clr)
                q_r <= {1'b0, 8'd0, clr_a, 7'd1, 576'd0, {18{1'b1}}};
            else if (do_rb)
                q_r <= {1'b1, 8'd0, rb_idx_h[20:4], 7'd1, 576'd0, 18'd0};
            else if (do_scan) begin
                q_r <= {1'b1, 8'd0, sa, SCAN_BURST, 576'd0, 18'd0};
                sr  <= sa;                                  // the burst's words come back in order from here
                sa  <= (sa == NWORD - {10'd0, SCAN_BURST}) ? 17'd0 : sa + {10'd0, SCAN_BURST};
            end else if (do_app) begin
                q_r <= {1'b0, log_addr(af_b, at), 7'd1, af_q[575:0], {18{1'b1}}};
                if (!log_full)
                    tailm[af_b] <= at + 1'b1;
                else
                    c_ldrop <= c_ldrop + {28'd0, af_q[573:570]};
            end else if (do_lrd)
                q_r <= {1'b1, log_addr(vb, vptr), {2'b00, lr_len}, 576'd0, 18'd0};
            else if (do_wb)
                q_r <= {1'b0, 8'd0, vb, r_a, 7'd1, r_word, 2'b00, r_be};
        end
        if (sync_pclr[2] ^ sync_pclr[1])
            c_ldrop <= 32'd0;
    end

    // ------------------------------------------------------------------
    // read data, one register behind the controller: scan FIFO, read-back answer, or log FIFO
    // ------------------------------------------------------------------
    reg          v0 = 1'b0;
    reg  [1:0]   k0 = K_SCAN;
    reg  [575:0] d0 = 576'd0;
    reg          u_rb_tog = 1'b0;               // toggles per read-back answer
    reg  [23:0]  u_rb_rgb = 24'd0;
    wire [7:0]   wused;
    assign       fw = v0 && (k0 == K_SCAN);
    wire         lf_v, lf_pop;
    wire [575:0] lf_q;
    fifo_ft #(.DW(576), .AW(5)) lf (.clk(uclk), .clr(!run), .wr(v0 && k0 == K_LOG), .wd(d0), .used(lf_used), .v(lf_v), .q(lf_q), .pop(lf_pop));
    always @(posedge uclk) begin
        v0 <= amm_readdatavalid;
        k0 <= rd_kind;
        d0 <= amm_readdata;
        scan_go <= (wused < 8'd224);            // room for a burst, with margin (256 deep)
        if (v0 && k0 == K_RB) begin
            u_rb_rgb <= d0[32*rb_idx_h[3:0] +: 24];
            u_rb_tog <= ~u_rb_tog;
        end
    end

    // ------------------------------------------------------------------
    // apply engine
    //   CLR0..2  wait for the ingest to drain, empty every log and fill count, clear the canvas
    //   SCAN, LOOK   look at one region per two clocks: due -> replay it
    //   LOG      read the log from head to the tail seen at the start; replay the entries into the staging RAM
    //   WB       walk the staging RAM (the touched words, or all when there were many): words with written pixels go
    //            to the canvas, their "written" bits are cleared
    //   DONE     head = the tail seen at the start
    // ------------------------------------------------------------------
    reg  [126:0] old = 127'd0, pend = 127'd0;   // region is due at any fill / was seen with a short log in this epoch
    reg  [EPOCHW-1:0] ep = 0;
    // replay: the log word being walked
    reg  [569:0] s_w = 570'd0;
    reg  [3:0]   s_n = 4'd0;                    // entries left in it
    wire [13:0]  s_pos = s_w[37:24];
    wire         s_ap = (as == A_LOG) && (s_n != 4'd0);
    assign       lf_pop = (as == A_LOG) && (s_n == 4'd0) && lf_v;
    // words touched by this replay, as far as 255 entries go (a word is listed again when another word came
    // between); with more, the write-back walks the whole region instead
    (* ramstyle = "MLAB, no_rw_check" *) reg [9:0] tl [0:255];
    reg  [7:0]   tl_n = 8'd0;                   // entries in the list
    reg          tl_all = 1'b0;                 // the list overflowed: walk every word
    reg          tl_lv = 1'b0;                  // tl_lw is the word of the previous entry
    reg  [9:0]   tl_lw = 10'd0;
    // staging RAM: per lane 1024 x {written, R, G, B}; read walk for the write-back
    reg  [9:0]   wa = 10'd0;                    // next word to read, or next entry of the list
    reg          wa_end = 1'b0;                 // all words have been read
    reg          qv = 1'b0;                     // the RAM outputs hold word qa
    reg  [9:0]   qa = 10'd0;
    wire [399:0] sq;                            // 16 x {written, colour}
    wire [15:0]  sq_w;
    wire [383:0] sq_c;
    wire         wb_adv = (as == A_WB) && (!r_v || r_take);
    reg          wb_ld = 1'b0;                  // the r_ registers were loaded in the last clock
    wire         wb_clr = wb_ld && (|r_be);                     // the word has moved on: its written bits go back to 0
    wire [9:0]   wlast = !tl_all ? {2'd0, tl_n} - 10'd1 : (vb == LASTR) ? 10'd575 : 10'd1023;
    reg  [9:0]   wsel = 10'd0;                  // the word that is read: entry wa of the list, or wa itself
    wire [9:0]   wa1 = wa + 10'd1;
    generate for (g = 0; g < 16; g = g + 1) begin : g_lane
        ram_sdp #(.DW(25), .AW(10)) m (.clk(uclk), .we((s_ap && s_pos[3:0] == g) || wb_clr), .wa(s_ap ? s_pos[13:4] : r_a),
                                       .wd(s_ap ? {1'b1, s_w[23:0]} : 25'd0), .re(wb_adv), .ra(wsel), .q(sq[25*g +: 25]));
        assign sq_w[g] = sq[25*g + 24];
        assign sq_c[24*g +: 24] = sq[25*g +: 24];
    end endgenerate
    wire [LOGW-1:0] lr_lm = vend - vptr;                        // log words still to read (modulo the ring)
    wire [LOGW:0] lr_left = {1'b0, lr_lm};
    wire [LOGW:0] lr_wrap = {1'b1, {LOGW{1'b0}}} - {1'b0, vptr};   // words up to the end of the ring

    always @(posedge uclk or negedge urst_n) begin
        if (!urst_n) begin
            as       <= A_CLR0;
            ing_hold <= 1'b1;
            clr_cnt  <= 1'b0;
            r_v      <= 1'b0;
            qv       <= 1'b0;
            s_n      <= 4'd0;
            wb_ld    <= 1'b0;
            old      <= 127'd0;
            pend     <= 127'd0;
        end else begin
            ep <= ep + 1'b1;
            wb_ld <= wb_adv && qv;
            if (&ep) begin
                old  <= old | pend;
                pend <= 127'd0;
            end
            case (as)
                A_CLR0: begin
                    ing_hold <= 1'b1;
                    clr_i    <= 7'd0;
                    clr_ph   <= 1'b0;
                    if (ing_hold && run && !f_v && !af_v && free && !q_v) begin
                        clr_cnt <= 1'b1;
                        as      <= A_CLR1;
                    end
                end
                A_CLR1: begin                               // per region two clocks: tail into sc_t, then head = sc_t
                    clr_ph <= !clr_ph;                      // (below) and the next region; cnt = 0 by the ingest
                    sc_t   <= st_;
                    if (clr_ph) begin
                        clr_i <= clr_i + 7'd1;
                        if (clr_i == LASTR) begin
                            clr_cnt <= 1'b0;
                            as      <= A_CLR2;
                        end
                    end
                end
                A_CLR2: begin
                    if (!clearing && !(sync_clear[2] ^ sync_clear[1])) begin
                        ing_hold <= 1'b0;
                        old      <= 127'd0;
                        pend     <= 127'd0;
                        as       <= A_SCAN;
                    end
                end
                A_SCAN: begin                               // the region's pointers into registers
                    sc_h <= sh_;
                    sc_t <= st_;
                    sc_f <= sfill;
                    as   <= clr_req ? A_CLR0 : A_LOOK;
                end
                A_LOOK: begin
                    as <= A_SCAN;
                    if (sc_f >= THRESH || (old[sb] && sc_f != 0)) begin
                        vb      <= sb;
                        vptr    <= sc_h;
                        vend    <= sc_t;
                        issued  <= 0;
                        applied <= 0;
                        old[sb]  <= 1'b0;
                        pend[sb] <= 1'b0;
                        tl_n    <= 8'd0;
                        tl_all  <= 1'b0;
                        tl_lv   <= 1'b0;
                        as      <= A_LOG;
                    end else begin
                        if (sc_f != 0)
                            pend[sb] <= 1'b1;
                        sb <= (sb == LASTR) ? 7'd0 : sb + 7'd1;
                    end
                end
                A_LOG: begin
                    if (free && do_lrd) begin
                        vptr   <= vptr + {{(LOGW-5){1'b0}}, lr_len};
                        issued <= issued + {{(LOGW-4){1'b0}}, lr_len};
                    end
                    if (lf_pop) begin
                        s_w <= lf_q[569:0];
                        s_n <= lf_q[573:570];
                        if (lf_q[573:570] == 4'd0)
                            applied <= applied + 1'b1;
                    end else if (s_n != 4'd0) begin
                        if (!tl_lv || tl_lw != s_pos[13:4]) begin       // another word than the entry before
                            tl_lv <= 1'b1;
                            tl_lw <= s_pos[13:4];
                            if (tl_n == 8'd255)
                                tl_all <= 1'b1;
                            else
                                tl_n <= tl_n + 8'd1;
                        end
                        s_w <= s_w >> 38;
                        s_n <= s_n - 4'd1;
                        if (s_n == 4'd1)
                            applied <= applied + 1'b1;
                    end
                    if (vptr == vend && issued == applied && !(free && do_lrd)) begin
                        wa     <= 10'd0;
                        wsel   <= tl_all ? 10'd0 : tl[0];
                        wa_end <= 1'b0;
                        qv     <= 1'b0;
                        as     <= A_WB;
                    end
                end
                A_WB: begin
                    if (wb_adv) begin
                        r_v  <= qv && (|sq_w);
                        r_a  <= qa;
                        r_d  <= sq_c;
                        r_be <= sq_w;
                        qv   <= !wa_end;
                        qa   <= wsel;
                        if (!wa_end) begin
                            wa     <= wa1;
                            wsel   <= tl_all ? wa1 : tl[wa1[7:0]];
                            wa_end <= (wa == wlast);
                        end
                        if (wa_end && !qv && !(qv && (|sq_w)))
                            as <= A_DONE;
                    end
                end
                A_DONE: begin
                    if (!r_v) begin                         // head = the tail seen at the start (below)
                        sb <= (vb == LASTR) ? 7'd0 : vb + 7'd1;
                        as <= A_SCAN;
                    end
                end
                default: as <= A_CLR0;
            endcase
        end
    end
    // log heads (written here only; sx = clr_i while the logs are emptied) and the list of touched words
    always @(posedge uclk) begin
        if (s_ap && (!tl_lv || tl_lw != s_pos[13:4]))
            tl[tl_n] <= s_pos[13:4];
        if (as == A_CLR1 && clr_ph)
            headm[clr_i] <= sc_t;
        else if (as == A_DONE && !r_v)
            headm[vb] <= vend;
    end
    // the next log read: 16 words, or what is left, or what fits before the end of the ring; lr_ok: the length
    // belongs to the current vptr
    always @(posedge uclk) begin
        lr_ok <= (as == A_LOG) && !(free && do_lrd);
        lf_room <= (lf_used <= 6'd12);
        lr_len <= (lr_left < {{(LOGW-4){1'b0}}, LOG_BURST} && lr_left <= lr_wrap) ? lr_left[4:0]
                : (lr_wrap < {{(LOGW-4){1'b0}}, LOG_BURST}) ? lr_wrap[4:0] : LOG_BURST;
    end

    // ------------------------------------------------------------------
    // sclk: read-back request and answer (about 50 clocks); black after 2048 clocks without an answer
    // ------------------------------------------------------------------
    reg         rb_wait = 1'b0;
    reg  [10:0] rb_tmo = 11'd0;
    reg  [2:0]  sync_rbans = 3'd0;
    always @(posedge sclk) begin
        sync_rbans <= {sync_rbans[1:0], u_rb_tog};
        rb_v <= 1'b0;
        if (rb_req) begin
            rb_idx_h <= rb_idx;
            rb_tog   <= ~rb_tog;
            rb_wait  <= 1'b1;
            rb_tmo   <= 11'd0;
        end else if (rb_wait) begin
            rb_tmo <= rb_tmo + 11'd1;
            if (sync_rbans[2] ^ sync_rbans[1]) begin
                rb_v    <= 1'b1;
                rb_rgb  <= u_rb_rgb;
                rb_wait <= 1'b0;
            end else if (&rb_tmo) begin
                rb_v    <= 1'b1;
                rb_rgb  <= 24'd0;
                rb_wait <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------
    // scan FIFO (uclk -> clk): {first word of a pass, 16 pixels}; read side cut into four 128-bit words
    // ------------------------------------------------------------------
    wire         wrempty_unused;
    wire [512:0] wq;                            // head of the FIFO
    wire [7:0]   wrused;
    wire         wempty;
    reg  [1:0]   sub = 2'd0;                    // 128-bit word of the head that goes next
    wire         fetch;
    dcfifo #(.lpm_width(513), .lpm_numwords(256), .lpm_widthu(8), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    f (.data({sr == 17'd0, d0[511:0]}), .wrreq(fw), .wrclk(uclk), .rdreq(fetch && sub == 2'd3), .rdclk(clk), .q(wq), .rdempty(wempty), .wrfull(),
       .wrusedw(wused), .rdusedw(wrused), .aclr(1'b0), .eccstatus(), .rdfull(), .wrempty(wrempty_unused));
    always @(posedge clk)
        if (fetch)
            sub <= sub + 2'd1;
    reg          sof_r = 1'b0;                  // first word of a pass at the head (the head stands still for two clocks
    always @(posedge clk)                       // before canvas_pcie looks at this flag)
        sof_r <= wq[512];
    wire [128:0] q = {sof_r && sub == 2'd0, wq[128*sub +: 128]};
    wire [8:0]   rused = (|wrused[7:3]) ? 9'd256 : {4'd0, wrused[2:0], 2'b00};     // in 128-bit words, saturated
    canvas_pcie pc (.clk(clk), .pclr(pclr), .on(on), .tbl_lo(tbl_lo), .tbl_hi(tbl_hi), .tbl_set(tbl_set),
                    .q(q), .rempty(wempty), .rused(rused), .fetch(fetch),
                    .m_address(m_address), .m_burstcount(m_burstcount), .m_writedata(m_writedata), .m_byteenable(m_byteenable),
                    .m_write(m_write), .m_waitrequest(m_waitrequest), .n_bursts(n_bursts), .n_frames(n_frames));
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// canvas_pcie - the PCIe end of the scan-out: 128-bit words from a show-ahead FIFO -> bursts of 16 words (256 bytes)
// into the host framebuffer.
// ---------------------------------------------------------------------------------------------------------------------
module canvas_pcie (
    input  wire         clk,                    // PCIe application clock
    input  wire         pclr,                   // counter clear (toggle)
    input  wire         on,                     // write into the host framebuffer (driver's table valid and writer enabled)
    input  wire [31:0]  tbl_lo, tbl_hi,         // chunk table: address of chunk tbl_set[2:0], written when tbl_set[4] toggles
    input  wire [4:0]   tbl_set,
    // scan FIFO, read side (show-ahead): {first word of a pass, four pixels}
    input  wire [128:0] q,
    input  wire         rempty,
    input  wire [8:0]   rused,
    output wire         fetch,                  // a word moves from the FIFO into the burst pipeline
    // Avalon-MM write master to hip.txs
    output reg  [63:0]  m_address = 64'd0,
    output wire [5:0]   m_burstcount,
    output wire [127:0] m_writedata,
    output wire [15:0]  m_byteenable,
    output wire         m_write,
    input  wire         m_waitrequest,
    output wire [31:0]  n_bursts, n_frames      // PCIe bursts, completed passes
);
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
    reg          bdone = 1'b0;                  // a burst was completed in the last clock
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
        bdone <= 1'b0;
        if (bdone) c_bursts <= c_bursts + 32'd1;        // counted a clock late: waitrequest stays off the counter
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
                    bdone <= 1'b1;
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
    assign n_bursts = c_bursts;
    assign n_frames = c_frames;
endmodule
