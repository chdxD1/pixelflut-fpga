// SPDX-License-Identifier: MIT
// =====================================================================================================================
// tcpeng.v - TCP server for the classic ASCII Pixelflut protocol: a streaming path for pixel floods, one frame word
// per clock, and the sequential engine (tcpslow.v) for everything else (QSFP TX clock)
//
// Position in the datapath:
//   rx_mac --(frames to my_mac with IP protocol TCP)--> fw_fifo --> tcpeng --px (3 per clock)--> px_in3
//                                                                     \--fw--> fw_fifo (store and forward) -> fw_arb -> tx_mac
//
// A 40G link delivers one 32-byte frame word per clock. The streaming path keeps up with that: every stage takes a
// word per clock, nothing waits for a segment to finish. It handles only the common case and never guesses:
//   in-order segment of a known connection, flags ACK (PSH allowed), whose payload is nothing but complete or
//   continued "PX x y colour" lines, at most three line ends per frame word, no line of 32 bytes or more
// (also the bare ACKs a client sends). Any other frame is "slow": the streaming path forgets the frame and
// everything behind it, the input goes back to the frame's first word, and tcpslow processes that one frame the
// sequential way (SYN, FIN, RST, out of order, unknown connection, pixel reads, SIZE, HELP, odd text). Then the
// streaming path continues behind it. A frame that turns slow halfway may already have painted pixels; tcpslow
// paints them again.
//
//   rewind buffer   256 frame words between the input FIFO and both paths; a frame's words are released when the
//                   frame has been committed
//   F1 .. F9        the words travel; the header words are collected, the fields registered, the connection table
//                   read, the result queued per frame
//   F9 -> F10       payload bytes of the word moved to byte 0 (frame offsets from the header)
//   F10 -> F12      positions of up to three newlines
//   F12 (L)         lines: the first is the connection's unfinished line plus the head of the word, the next two
//                   come from the word alone; what follows the last newline is the new unfinished line.
//                   Connection state comes from the table, or from the frames ahead that are not committed yet
//                   (bypass list). At the frame's last word the new state goes into the bypass list and a commit
//                   token travels along with the lines.
//   px_line x 3     six stages: pixels
//   commit          table write, ACK (built by a small sequencer behind a FIFO), buffer released
// A line that fails in a decoder makes its frame slow as well; nothing of that frame was committed.
//
// The whole streaming path stops while the pixel FIFO behind it or the ACK FIFO is nearly full.
//
// Connection table: block RAM, two ways of NCONN / 2 entries, indexed by a hash of the remote address and port;
// entry = {valid, v6, remote address, remote port, rcv_nxt, snd_nxt, unfinished line {discarding, count, 32 bytes}}.
// tcpslow opens and closes connections; the streaming path only advances rcv_nxt and the unfinished line.
// =====================================================================================================================
module tcpeng #(
    parameter NCONN = 4096,                     // connection table entries (a power of two)
    parameter [15:0] WINMIN = 16'd2920          // smallest window ever advertised (two segments)
) (
    input  wire         clk,
    input  wire         clr,                    // counter clear (toggle)
    input  wire         en,                     // engine enabled (frames are drained and ignored otherwise)
    input  wire [47:0]  my_mac,                 // wire order: [47:40] is the first byte
    input  wire [31:0]  my_ip4,
    input  wire [127:0] my_ip6,
    input  wire [15:0]  port,                   // TCP port
    input  wire [15:0]  width, height,
    // frames in (from a fw_fifo: whole frames, show-ahead)
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    output wire         irdy,
    // frames out (to a store-and-forward fw_fifo; one word per pulse, no back-pressure)
    output wire         ov, osop, oeop,
    output wire [5:0]   olb,
    output wire [255:0] od,
    input  wire [16:0]  rx_free,                // free words in the input frame FIFO (for the advertised window)
    // pixels to px_in3: up to three per clock, lane 0 first
    output reg  [2:0]   px_v = 3'd0,
    output reg  [47:0]  px_x = 48'd0, px_y = 48'd0,
    output reg  [71:0]  px_rgb = 72'd0,
    input  wire         px_hold,                // the pixel FIFO is nearly full
    // canvas read-back: a request, answered within 2048 clocks (never, for a position outside the canvas)
    output wire         rd_req,
    output wire [15:0]  rd_x, rd_y,
    input  wire         rd_v,
    input  wire [23:0]  rd_rgb,
    output wire [31:0]  n_syn, n_px, n_bytes    // connections opened, pixels set, payload bytes parsed
);
    localparam IW = $clog2(NCONN) - 1;          // index bits of one way
    localparam EW = 1 + 1 + 128 + 16 + 32 + 32 + 263;
    localparam FW = 1 + 128 + 16 + 48 + 32 + 6 + 12 + 12 + 16 + 1 + 1 + 1 + 32 + 32 + 263;   // frame record (below)

    // ------------------------------------------------------------------
    // helpers
    // ------------------------------------------------------------------
    function [15:0]  w16;  input [15:0]  v; begin w16 = {v[7:0], v[15:8]}; end endfunction
    function [31:0]  w32;  input [31:0]  v; begin w32 = {v[7:0], v[15:8], v[23:16], v[31:24]}; end endfunction
    function [47:0]  w48;  input [47:0]  v; begin w48 = {v[7:0], v[15:8], v[23:16], v[31:24], v[39:32], v[47:40]}; end endfunction
    function [127:0] w128; input [127:0] v; integer i; begin for (i = 0; i < 16; i = i + 1) w128[8*i +: 8] = v[8*(15-i) +: 8]; end endfunction
    function [23:0]  s128; input [127:0] v; integer i; begin s128 = 24'd0; for (i = 0; i < 8; i = i + 1) s128 = s128 + v[16*i +: 16]; end endfunction
    function [15:0]  fold; input [23:0] v; reg [16:0] f; begin f = {1'b0, v[15:0]} + {9'd0, v[23:16]}; fold = f[15:0] + {15'd0, f[16]}; end endfunction
    function [255:0] keep; input [255:0] d; input [5:0] n; integer k; begin        // the first n bytes, zeros after them
        for (k = 0; k < 32; k = k + 1) keep[8*k +: 8] = (k < n) ? d[8*k +: 8] : 8'h00;
    end endfunction
    function [IW-1:0] thash; input [127:0] a; input [15:0] p; input v6; integer k; reg [31:0] f; begin
        f = {p, p[7:0], p[15:8]} ^ {31'd0, v6};
        for (k = 0; k < 4; k = k + 1) f = f ^ a[32*k +: 32];
        f = f ^ (f >> 11) ^ (f >> 22);
        thash = f[IW-1:0];
    end endfunction

    // ------------------------------------------------------------------
    // modes
    // ------------------------------------------------------------------
    localparam [1:0] M_FAST = 2'd0,             // streaming
                     M_DRAIN = 2'd1,            // a frame turned slow: older frames finish
                     M_SLOW = 2'd2,             // tcpslow takes the frame from the rewind buffer
                     M_SWAIT = 2'd3;            // ... and finishes it
    reg  [1:0]  mode = M_FAST;
    wire        af_afull;                       // ACK FIFO nearly full
    wire        stall = px_hold || af_afull;
    wire        fen = (mode == M_FAST) && !stall;                       // the front of the streaming path moves
    wire        den = (mode == M_FAST || mode == M_DRAIN) && !stall;    // decoders and commit move
    wire        ev_l, ev_d;                     // a frame turns slow: at L / at a decoder output

    // ------------------------------------------------------------------
    // rewind buffer: {err, sop, eop, lb, data} per word; wp write, rp read, cp released up to here, ep end of the
    // last complete frame
    // ------------------------------------------------------------------
    reg  [264:0] rbm [0:255];
    reg  [264:0] rq = 265'd0;                   // RAM output = stage F1
    reg  [8:0]  wp = 9'd0, rp = 9'd0, cp = 9'd0, ep = 9'd0;
    wire [8:0]  rb_used = wp - cp;
    reg         irdy_r = 1'b0;                  // registered: the input FIFO's read enable depends on registers only
    always @(posedge clk) irdy_r <= (rb_used < 9'd248);
    assign      irdy = irdy_r;
    reg         sv = 1'b0;                      // slow mode: rq holds the word at rp
    reg         s_feed = 1'b0;                  // slow mode: the frame is being handed over
    wire        s_iv = sv && s_feed;
    wire        s_irdy;
    wire        s_pop = s_iv && s_irdy;
    wire        can_read = (rp != ep);
    wire [7:0]  ra = (mode == M_SLOW && s_pop) ? rp[7:0] + 8'd1 : rp[7:0];
    always @(posedge clk) begin
        if (iv && irdy) begin
            rbm[wp[7:0]] <= {ierr, isop, ieop, ilb, id};
            wp <= wp + 9'd1;
            if (ieop) ep <= wp + 9'd1;
        end
        if (fen || mode == M_SLOW)
            rq <= rbm[ra];
    end
    wire        rq_err = rq[264], rq_sop = rq[263], rq_eop = rq[262];
    wire [5:0]  rq_lb = rq[261:256];

    // ------------------------------------------------------------------
    // connection table (shared with tcpslow, one of the two at a time)
    // ------------------------------------------------------------------
    reg  [EW-1:0] tw0 [0:NCONN/2-1];
    reg  [EW-1:0] tw1 [0:NCONN/2-1];
    reg  [EW-1:0] q0 = {EW{1'b0}}, q1 = {EW{1'b0}};
    integer       si;
    initial for (si = 0; si < NCONN / 2; si = si + 1) begin
        tw0[si] = {EW{1'b0}};
        tw1[si] = {EW{1'b0}};
    end
    wire          fastish = (mode == M_FAST || mode == M_DRAIN);
    wire [IW-1:0] s_tidx;                       // tcpslow: index, write
    wire          s_twe, s_tway;
    wire [EW-1:0] s_twd;
    wire [IW-1:0] f_ridx;                       // streaming path: read index, write
    reg           f_twe = 1'b0, f_tway = 1'b0;
    reg  [IW-1:0] f_widx = 0;
    reg  [EW-1:0] f_twd = {EW{1'b0}};
    wire [IW-1:0] t_ra = fastish ? f_ridx : s_tidx;
    wire [IW-1:0] t_wa = fastish ? f_widx : s_tidx;
    wire          t_we = fastish ? f_twe : s_twe;
    wire          t_ww = fastish ? f_tway : s_tway;
    wire [EW-1:0] t_wd = fastish ? f_twd : s_twd;
    always @(posedge clk) begin
        q0 <= tw0[t_ra];
        q1 <= tw1[t_ra];
        if (t_we && !t_ww) tw0[t_wa] <= t_wd;
        if (t_we && t_ww)  tw1[t_wa] <= t_wd;
    end

    // ------------------------------------------------------------------
    // F1 .. F9: the words travel. fv/fa/fi/fd[k] = valid, buffer address, word number in its frame and
    // {err, sop, eop, lb, data} of the word in stage k (stage 1 is the RAM output rq).
    // ------------------------------------------------------------------
    reg         fv [1:9];
    reg  [8:0]  fa [1:9];
    reg  [5:0]  fi [2:9];
    reg  [264:0] fd [2:9];
    reg  [5:0]  wic = 6'd0;                     // word number of the last word that left F1
    wire [5:0]  wi1 = rq_sop ? 6'd0 : wic + 6'd1;
    reg  [767:0] fh = 768'd0;                   // the frame's first three words (of the frame whose words are at F2)
    integer     k;
    initial for (k = 1; k <= 9; k = k + 1) begin
        fv[k] = 1'b0;
        fa[k] = 9'd0;
        if (k >= 2) begin fi[k] = 6'd0; fd[k] = 265'd0; end
    end
    wire        flush_f = ev_l || ev_d;         // forget the frame at L and everything behind it

    // header fields from fh (big-endian), as in tcpslow
    function [7:0]  HB;  input [6:0] i; begin HB = fh[8*i +: 8]; end endfunction
    function [15:0] H16; input [6:0] i; begin H16 = {fh[8*i +: 8], fh[8*(i+1) +: 8]}; end endfunction
    function [31:0] H32; input [6:0] i; begin H32 = {fh[8*i +: 8], fh[8*(i+1) +: 8], fh[8*(i+2) +: 8], fh[8*(i+3) +: 8]}; end endfunction
    function [127:0] H128; input [6:0] i; integer j; begin H128 = 128'd0; for (j = 0; j < 16; j = j + 1) H128 = (H128 << 8) | fh[8*(i+j) +: 8]; end endfunction
    reg          p_v4, p_v6;
    reg  [3:0]   p_doff;
    reg  [15:0]  p_tlen;                         // TCP header + payload length
    always @(fh or my_ip4 or my_ip6 or port) begin
        p_v4   = (H16(7'd12) == 16'h0800) && (HB(7'd14) == 8'h45) && (HB(7'd23) == 8'd6) && (H32(7'd30) == my_ip4) && (H16(7'd36) == port);
        p_v6   = (H16(7'd12) == 16'h86DD) && (HB(7'd20) == 8'd6) && (H128(7'd38) == my_ip6) && (H16(7'd56) == port);
        p_doff = p_v6 ? HB(7'd66) >> 4 : HB(7'd46) >> 4;
        p_tlen = p_v6 ? H16(7'd18) : H16(7'd16) - 16'd20;
    end
    // the word at F2 completes the header: third word, or the second and last one (then IPv4 only)
    wire        trig = fv[2] && (fi[2] == 6'd2 || (fi[2] == 6'd1 && fd[2][262]));
    // F3: registered fields
    reg         pr_v = 1'b0, pr_forus = 1'b0, pr_is6 = 1'b0;
    reg  [127:0] pr_rip = 128'd0;
    reg  [15:0] pr_rport = 16'd0, pr_plen = 16'd0;
    reg  [47:0] pr_rmac = 48'd0;
    reg  [31:0] pr_seq = 32'd0;
    reg  [5:0]  pr_flags = 6'd0;
    reg  [11:0] pr_poff = 12'd0, pr_pend = 12'd0;
    assign      f_ridx = thash(pr_rip, pr_rport, pr_is6);
    // F4: the same again, next to the table's answer
    reg         p4_v = 1'b0, p4_forus = 1'b0, p4_is6 = 1'b0;
    reg  [127:0] p4_rip = 128'd0;
    reg  [15:0] p4_rport = 16'd0, p4_plen = 16'd0;
    reg  [47:0] p4_rmac = 48'd0;
    reg  [31:0] p4_seq = 32'd0;
    reg  [5:0]  p4_flags = 6'd0;
    reg  [11:0] p4_poff = 12'd0, p4_pend = 12'd0;
    wire [144:0] p4_key = {p4_is6, p4_rip, p4_rport};
    wire        m0 = q0[EW-1] && (q0[EW-2 -: 145] == p4_key);
    wire        m1 = q1[EW-1] && (q1[EW-2 -: 145] == p4_key);
    wire [EW-1:0] mq = m1 ? q1 : q0;
    // frame record: {v6, rip, rport, rmac, seq, flags, poff, pend, plen, for us, hit, way, rcv_nxt, snd_nxt, line}
    wire [FW-1:0] ff_d = {p4_is6, p4_rip, p4_rport, p4_rmac, p4_seq, p4_flags, p4_poff, p4_pend, p4_plen, p4_forus,
                          m0 || m1, m1, mq[326:295], mq[294:263], mq[262:0]};
    wire        ff_v, ff_pop;
    wire [FW-1:0] ff_q;
    wire [3:0]  ff_used;
    fifo_ft #(.DW(FW), .AW(3)) ff (.clk(clk), .clr(flush_f || !fastish), .wr(fen && p4_v), .wd(ff_d), .used(ff_used), .v(ff_v), .q(ff_q), .pop(ff_pop));
    // frame records of the frames whose words are at F9, F10, F11, F12
    reg  [FW-1:0] a_r = {FW{1'b0}}, b_r = {FW{1'b0}}, c_r = {FW{1'b0}}, l_r = {FW{1'b0}};
    reg  [8:0]  a_sa = 9'd0, b_sa = 9'd0, c_sa = 9'd0, l_sa = 9'd0;     // buffer address of the frame's first word
    assign      ff_pop = fen && fv[8] && fd[8][263];                    // the first word moves to F9: its record with it

    // ------------------------------------------------------------------
    // F9 -> F10: payload bytes of the word to byte 0; newline flags
    // ------------------------------------------------------------------
    wire [11:0] a_base = {1'b0, fi[9], 5'd0};                           // frame offset of the word at F9
    wire [11:0] a_poff = a_r[FW-232 -: 12];
    wire [11:0] a_pend = a_r[FW-244 -: 12];
    wire [11:0] a_lo12 = (a_poff > a_base) ? a_poff - a_base : 12'd0;
    wire [11:0] a_hi12 = (a_pend > a_base) ? a_pend - a_base : 12'd0;
    wire [5:0]  a_lo = (a_lo12 > 12'd32) ? 6'd32 : a_lo12[5:0];
    wire [5:0]  a_hi = (a_hi12 > 12'd32) ? 6'd32 : a_hi12[5:0];
    wire [5:0]  a_n = (a_hi > a_lo) ? a_hi - a_lo : 6'd0;               // payload bytes in the word
    wire        a_short = fd[9][262] && (a_hi12 > {6'd0, fd[9][261:256]});   // the frame ends before its payload does
    wire [255:0] a_sh = fd[9][255:0] >> {a_lo[4:0], 3'b000};
    reg         x_v = 1'b0, x_sop = 1'b0, x_eop = 1'b0, x_err = 1'b0;   // stage F10
    reg  [8:0]  x_a = 9'd0;
    reg  [255:0] x_d = 256'd0;                  // payload bytes, zeros behind them
    reg  [5:0]  x_n = 6'd0;
    reg  [31:0] x_nl = 32'd0;
    integer     xi;

    // ------------------------------------------------------------------
    // F10 -> F11: newlines per group of 8 bytes; F11 -> F12: the first three and the last of the word
    // ------------------------------------------------------------------
    // one group: {any, last[2:0], third[2:0], second[2:0], first[2:0], count[2:0] (4 = more than three)}
    function [15:0] grp; input [7:0] m; integer j; reg [2:0] c, p1, p2, p3, pl; begin
        c = 3'd0; p1 = 3'd0; p2 = 3'd0; p3 = 3'd0; pl = 3'd0;
        for (j = 0; j < 8; j = j + 1) if (m[j]) begin
            if (c == 3'd0) p1 = j[2:0];
            if (c == 3'd1) p2 = j[2:0];
            if (c == 3'd2) p3 = j[2:0];
            if (c != 3'd4) c = c + 3'd1;
            pl = j[2:0];
        end
        grp = {|m, pl, p3, p2, p1, c};
    end endfunction
    reg         y_v = 1'b0, y_sop = 1'b0, y_eop = 1'b0, y_err = 1'b0;   // stage F11
    reg  [8:0]  y_a = 9'd0;
    reg  [255:0] y_d = 256'd0;
    reg  [5:0]  y_n = 6'd0;
    reg  [63:0] y_g = 64'd0;                    // the four groups
    // newline number k (1..3) of the word: {found, position}
    function [5:0] nth; input [63:0] g; input [2:0] kk; integer j; reg [2:0] pre, c, loc; reg done; begin
        nth = 6'd0; pre = 3'd0; done = 1'b0;
        for (j = 0; j < 4; j = j + 1) begin
            c = g[16*j +: 3];
            if (!done && kk > pre && kk <= pre + c) begin
                loc = (kk - pre == 3'd1) ? g[16*j + 3 +: 3] : (kk - pre == 3'd2) ? g[16*j + 6 +: 3] : g[16*j + 9 +: 3];
                nth = {1'b1, j[1:0], loc};
                done = 1'b1;
            end
            pre = (pre + c > 3'd4) ? 3'd4 : pre + c;
        end
    end endfunction
    function [2:0] ntot; input [63:0] g; integer j; reg [3:0] t; begin
        t = 4'd0;
        for (j = 0; j < 4; j = j + 1) t = t + {1'b0, g[16*j +: 3]};
        ntot = (t > 4'd4) ? 3'd4 : t[2:0];
    end endfunction
    function [4:0] nlast; input [63:0] g; integer j; begin
        nlast = 5'd0;
        for (j = 0; j < 4; j = j + 1) if (g[16*j + 15]) nlast = {j[1:0], g[16*j + 12 +: 3]};
    end endfunction
    reg         w_v = 1'b0, w_sop = 1'b0, w_eop = 1'b0, w_err = 1'b0;   // stage F12 = L
    reg  [8:0]  w_a = 9'd0;
    reg  [255:0] w_d = 256'd0;
    reg  [5:0]  w_n = 6'd0;
    reg  [2:0]  w_c = 3'd0;                     // newlines in the word (4 = more than three)
    reg  [4:0]  w_p1 = 5'd0, w_p2 = 5'd0, w_p3 = 5'd0, w_pl = 5'd0;
    reg         x_short = 1'b0, y_short = 1'b0, w_short = 1'b0;

    // ------------------------------------------------------------------
    // L: the frame at F12. Record fields, bypass list, effective connection state, unfinished line.
    // ------------------------------------------------------------------
    wire        l_is6 = l_r[FW-1];
    wire [127:0] l_rip = l_r[FW-2 -: 128];
    wire [15:0] l_rport = l_r[FW-130 -: 16];
    wire [47:0] l_rmac = l_r[FW-146 -: 48];
    wire [31:0] l_seq = l_r[FW-194 -: 32];
    wire [5:0]  l_flags = l_r[FW-226 -: 6];
    wire [15:0] l_plen = l_r[FW-256 -: 16];
    wire        l_forus = l_r[FW-272];
    wire        l_hit = l_r[FW-273];
    wire        l_way = l_r[FW-274];
    wire [31:0] l_rcv = l_r[326:295];
    wire [31:0] l_snd = l_r[294:263];
    wire [262:0] l_line = l_r[262:0];
    wire [144:0] l_key = {l_is6, l_rip, l_rport};
    // bypass list: the state frames ahead will write, youngest first
    reg  [7:0]  bp_v = 8'd0;
    reg  [144:0] bp_key [0:7];
    reg         bp_way [0:7];
    reg  [31:0] bp_rcv [0:7];
    reg  [31:0] bp_snd [0:7];
    reg  [262:0] bp_line [0:7];
    reg         bm;                             // a frame ahead belongs to the same connection
    reg  [2:0]  bi;
    integer     bj;
    always @(*) begin
        bm = 1'b0;
        bi = 3'd0;
        for (bj = 7; bj >= 0; bj = bj - 1)
            if (bp_v[bj] && bp_key[bj] == l_key) begin
                bm = 1'b1;
                bi = bj[2:0];
            end
    end
    // effective state of the frame at L, valid from its second word on
    reg         e_fast = 1'b0;                  // the frame qualifies for the streaming path
    reg         e_way = 1'b0;
    reg  [31:0] e_rcv = 32'd0, e_snd = 32'd0;
    reg  [247:0] car_d = 248'd0;                // unfinished line
    reg  [4:0]  car_n = 5'd0;
    wire [31:0] x_rcv = bm ? bp_rcv[bi] : l_rcv;
    wire [262:0] x_line = bm ? bp_line[bi] : l_line;
    wire        x_fast = en && l_forus && (bm || l_hit) && ((l_flags & 6'b010111) == 6'b010000) && (l_seq == x_rcv) && !x_line[262];

    // the word's lines
    wire [5:0]  la_n6 = {1'b0, car_n} + {1'b0, w_p1};                   // first line: unfinished line + head of the word
    wire [511:0] w_app = {264'd0, car_d} | ({256'd0, w_d} << {car_n, 3'b000});
    wire [5:0]  lb_n6 = {1'b0, w_p2} - {1'b0, w_p1} - 6'd1;
    wire [5:0]  lc_n6 = {1'b0, w_p3} - {1'b0, w_p2} - 6'd1;
    wire [5:0]  w_p1n = {1'b0, w_p1} + 6'd1;
    wire [5:0]  w_p2n = {1'b0, w_p2} + 6'd1;
    wire [5:0]  w_pln = {1'b0, w_pl} + 6'd1;
    wire [5:0]  cn_nl = w_n - w_pln;                                    // unfinished line behind the last newline
    wire [5:0]  cn_no = {1'b0, car_n} + w_n;                            // ... or the old one, longer
    wire        w_pay = w_v && !w_sop && e_fast && (w_n != 6'd0);
    wire        bad_line = w_pay && ((w_c == 3'd4) || (w_c != 3'd0 && la_n6 > 6'd31) || (w_c == 3'd0 && cn_no > 6'd31));
    wire [4:0]  car_n_nx = !w_pay ? car_n : (w_c != 3'd0) ? cn_nl[4:0] : cn_no[4:0];
    wire [255:0] car_cut = keep(w_d >> {w_pln, 3'b000}, cn_nl);
    wire [247:0] car_d_nx = !w_pay ? car_d : (w_c != 3'd0) ? car_cut[247:0] : w_app[247:0];
    assign      ev_l = fen && w_v && !w_sop && (!e_fast || bad_line || (w_eop && (w_err || w_short)));
    wire        l_done = fen && w_v && w_eop && !ev_l && !ev_d;        // the frame leaves L in good order

    // lines to the decoders (stage F13) with the frame's first buffer address
    reg  [2:0]  ln_v = 3'd0;
    reg  [255:0] ln_d [0:2];
    reg  [5:0]  ln_n [0:2];
    reg  [8:0]  tg [0:6];                       // frame start address along the decoder stages
    // commit token along the decoder stages: {buffer address behind the frame, table index, way, entry, plen, rmac}
    localparam TW = 9 + IW + 1 + EW + 16 + 48;
    reg         tk_v [0:6];
    reg  [TW-1:0] tk [0:6];
    initial for (k = 0; k < 7; k = k + 1) begin
        tg[k] = 9'd0;
        tk_v[k] = 1'b0;
        tk[k] = {TW{1'b0}};
    end
    initial for (k = 0; k < 3; k = k + 1) begin
        ln_d[k] = 256'd0;
        ln_n[k] = 6'd0;
    end
    initial for (k = 0; k < 8; k = k + 1) begin
        bp_key[k] = 145'd0; bp_way[k] = 1'b0; bp_rcv[k] = 32'd0; bp_snd[k] = 32'd0; bp_line[k] = 263'd0;
    end
    wire [262:0] end_line = {1'b0, 1'b0, car_n_nx, 8'd0, car_d_nx};
    wire [31:0] end_rcv = e_rcv + {16'd0, l_plen};

    // decoders
    wire [2:0]  dv, dok, dskip, dbusy;
    wire [47:0] dx, dy;
    wire [71:0] drgb;
    genvar gi;
    generate for (gi = 0; gi < 3; gi = gi + 1) begin : g_dec
        px_line dec (.clk(clk), .en(den), .clr(ev_d), .i_v(ln_v[gi]), .i_d(ln_d[gi]), .i_n(ln_n[gi]),
                     .o_v(dv[gi]), .o_ok(dok[gi]), .o_skip(dskip[gi]), .o_x(dx[16*gi +: 16]), .o_y(dy[16*gi +: 16]),
                     .o_rgb(drgb[24*gi +: 24]), .o_d(), .o_n(), .busy(dbusy[gi]));
    end endgenerate
    assign      ev_d = den && (|(dv & ~dok));
    wire        commit = den && tk_v[6] && !ev_d;
    wire [TW-1:0] ck = tk[6];
    wire [15:0] ck_plen = ck[63:48];
    wire [EW-1:0] ck_e = ck[64 +: EW];

    // ------------------------------------------------------------------
    // ACK FIFO and sequencer: {v6, rmac, rip, rport, seq, ack, window}
    // ------------------------------------------------------------------
    wire [16:0] wf_w = (rx_free > 17'd640) ? rx_free - 17'd640 : 17'd0;
    wire [21:0] wf_b = {wf_w, 4'd0} + {1'b0, wf_w, 3'd0};
    wire [21:0] wf_c = wf_b >> 3;
    wire [15:0] win_next = (|wf_c[21:16]) ? 16'hFFFF : (wf_c[15:0] < WINMIN) ? WINMIN : wf_c[15:0];
    reg  [15:0] win_r = 16'hFFFF;
    always @(posedge clk) win_r <= win_next;
    wire        ak_v, ak_pop;
    wire [272:0] ak_q;
    wire [4:0]  ak_used;
    wire [272:0] ak_d = {ck_e[EW-2], ck[47:0], ck_e[EW-3 -: 128], ck_e[EW-131 -: 16], ck_e[294:263], ck_e[326:295], win_r};
    fifo_ft #(.DW(273), .AW(4)) ak (.clk(clk), .clr(1'b0), .wr(commit && ck_plen != 16'd0), .wd(ak_d), .used(ak_used), .v(ak_v), .q(ak_q), .pop(ak_pop));
    assign      af_afull = (ak_used >= 5'd10);
    reg  [2:0]  es = 3'd0;                      // 0 idle, 1..3 checksums, 4.. words
    reg  [272:0] ar = 273'd0;
    wire        a6 = ar[272];                   // the ACK being built: IPv6, and its fields
    wire [47:0] k_rmac = ar[271:224];
    wire [127:0] k_rip = ar[223:96];
    wire [15:0] k_rport = ar[95:80];
    wire [31:0] k_seq = ar[79:48], k_ack = ar[47:16];
    wire [15:0] k_win = ar[15:0];
    reg  [23:0] sL = 24'd0, sR = 24'd0, sT = 24'd0, tot4 = 24'd0, totT = 24'd0;
    reg  [15:0] ck4 = 16'd0, ckT = 16'd0;
    wire [111:0] h_eth = {a6 ? 16'hDD86 : 16'h0008, w48(my_mac), w48(k_rmac)};
    wire [159:0] h_ip4 = {w32(k_rip[31:0]), w32(my_ip4), w16(ck4), 16'h0640, 16'h0040, 16'h0000, w16(16'd40), 16'h0045};
    wire [319:0] h_ip6 = {w128(k_rip), w128(my_ip6), 8'd64, 8'h06, w16(16'd20), 32'h0000_0060};
    wire [159:0] h_tcp = {16'h0000, w16(ckT), w16(k_win), 8'h10, 8'h50, w32(k_ack), w32(k_seq), w16(k_rport), w16(port)};
    wire [767:0] hdrw = a6 ? {176'd0, h_tcp, h_ip6, h_eth} : {336'd0, h_tcp, h_ip4, h_eth};
    wire [6:0]  hlen = a6 ? 7'd74 : 7'd54;
    wire [1:0]  hlast = a6 ? 2'd2 : 2'd1;
    reg         f_ov = 1'b0, f_osop = 1'b0, f_oeop = 1'b0;
    reg  [5:0]  f_olb = 6'd0;
    reg  [255:0] f_od = 256'd0;
    wire [1:0]  ew = es[1:0];                   // word being sent in states 4..6
    assign      ak_pop = (es == 3'd0) && ak_v && fastish;
    always @(posedge clk) begin
        f_ov <= 1'b0;
        case (es)
            3'd0: if (ak_pop) begin
                ar <= ak_q;
                es <= 3'd1;
            end
            3'd1: begin
                sL <= a6 ? s128(my_ip6) : {8'd0, my_ip4[31:16]} + {8'd0, my_ip4[15:0]};
                sR <= a6 ? s128(k_rip) : {8'd0, k_rip[31:16]} + {8'd0, k_rip[15:0]};
                sT <= {8'd0, port} + {8'd0, k_rport} + {8'd0, k_seq[31:16]} + {8'd0, k_seq[15:0]} + {8'd0, k_ack[31:16]} + {8'd0, k_ack[15:0]}
                      + 24'h005010 + {8'd0, k_win} + 24'd6 + 24'd20;
                es <= 3'd2;
            end
            3'd2: begin
                totT <= sL + sR + sT;
                tot4 <= 24'h004500 + 24'd40 + 24'h004000 + 24'h004006 + sL + sR;
                es <= 3'd3;
            end
            3'd3: begin
                ckT <= ~fold(totT);
                ck4 <= ~fold(tot4);
                es <= 3'd4;
            end
            default: begin
                f_od <= hdrw[256*ew +: 256];
                f_ov <= 1'b1;
                f_osop <= (ew == 2'd0);
                f_oeop <= (ew == hlast);
                f_olb <= (ew == hlast) ? hlen[5:0] - {ew[0], 5'd0} : 6'd32;
                es <= (ew == hlast) ? 3'd0 : es + 3'd1;
            end
        endcase
    end

    // ------------------------------------------------------------------
    // the streaming path's registers
    // ------------------------------------------------------------------
    // tcpslow's outputs
    wire        s_ov, s_osop, s_oeop, s_pxv;
    wire [5:0]  s_olb;
    wire [255:0] s_od;
    wire [15:0] s_pxx, s_pxy;
    wire [23:0] s_pxrgb;
    wire [31:0] s_npx, s_nbytes;
    reg  [31:0] c_px = 32'd0, c_bytes = 32'd0;
    reg  [2:0]  sclr = 3'd0;
    wire        s_at_hdr;
    wire        back_idle = !(|dbusy) && !(|ln_v) && !tk_v[0] && !tk_v[1] && !tk_v[2] && !tk_v[3] && !tk_v[4] && !tk_v[5] && !tk_v[6] && !f_twe;
    always @(posedge clk) begin
        sclr <= {sclr[1:0], clr};
        f_twe <= 1'b0;
        px_v <= 3'd0;

        // ---- front: F1 .. F12 ----
        if (fen) begin
            fv[1] <= can_read;
            fa[1] <= rp;
            if (can_read) rp <= rp + 9'd1;
            if (fv[1]) begin
                wic <= wi1;
                if (wi1 == 6'd0) fh[255:0] <= rq[255:0];
                if (wi1 == 6'd1) fh[511:256] <= rq[255:0];
                if (wi1 == 6'd2) fh[767:512] <= rq[255:0];
            end
            fv[2] <= fv[1];
            fa[2] <= fa[1];
            fi[2] <= wi1;
            fd[2] <= rq;
            for (k = 3; k <= 9; k = k + 1) begin
                fv[k] <= fv[k-1];
                fa[k] <= fa[k-1];
                fi[k] <= fi[k-1];
                fd[k] <= fd[k-1];
            end
            // F3: fields
            pr_v     <= trig;
            pr_forus <= (p_v4 || (p_v6 && fi[2] == 6'd2)) && (p_doff >= 4'd5) && (p_tlen >= {10'd0, p_doff, 2'b00});
            pr_is6   <= p_v6;
            pr_rip   <= p_v6 ? H128(7'd22) : {96'd0, H32(7'd26)};
            pr_rport <= p_v6 ? H16(7'd54) : H16(7'd34);
            pr_rmac  <= {HB(7'd6), HB(7'd7), HB(7'd8), HB(7'd9), HB(7'd10), HB(7'd11)};
            pr_seq   <= p_v6 ? H32(7'd58) : H32(7'd38);
            pr_flags <= p_v6 ? HB(7'd67) : HB(7'd47);
            pr_poff  <= (p_v6 ? 12'd54 : 12'd34) + {6'd0, p_doff, 2'b00};
            pr_plen  <= p_tlen - {10'd0, p_doff, 2'b00};
            pr_pend  <= (p_v6 ? 12'd54 : 12'd34) + p_tlen[11:0];
            // F4
            p4_v <= pr_v; p4_forus <= pr_forus; p4_is6 <= pr_is6; p4_rip <= pr_rip; p4_rport <= pr_rport; p4_rmac <= pr_rmac;
            p4_seq <= pr_seq; p4_flags <= pr_flags; p4_poff <= pr_poff; p4_plen <= pr_plen; p4_pend <= pr_pend;
            // frame records move with the frame's first word
            if (fv[8] && fd[8][263]) begin a_r <= ff_q; a_sa <= fa[8]; end
            if (fv[9] && fd[9][263]) begin b_r <= a_r; b_sa <= a_sa; end
            if (x_v && x_sop) begin c_r <= b_r; c_sa <= b_sa; end
            if (y_v && y_sop) begin l_r <= c_r; l_sa <= c_sa; end
            // F10
            x_v <= fv[9]; x_sop <= fd[9][263]; x_eop <= fd[9][262]; x_err <= fd[9][264]; x_a <= fa[9];
            x_d <= keep(a_sh, a_n);
            x_n <= a_n;
            x_short <= a_short;
            for (xi = 0; xi < 32; xi = xi + 1) x_nl[xi] <= (xi < a_n) && (a_sh[8*xi +: 8] == 8'h0A);
            // F11
            y_v <= x_v; y_sop <= x_sop; y_eop <= x_eop; y_err <= x_err; y_a <= x_a; y_d <= x_d; y_n <= x_n; y_short <= x_short;
            y_g <= {grp(x_nl[31:24]), grp(x_nl[23:16]), grp(x_nl[15:8]), grp(x_nl[7:0])};
            // F12
            w_v <= y_v; w_sop <= y_sop; w_eop <= y_eop; w_err <= y_err; w_a <= y_a; w_d <= y_d; w_n <= y_n; w_short <= y_short;
            w_c <= ntot(y_g);
            w_p1 <= nth(y_g, 3'd1);
            w_p2 <= nth(y_g, 3'd2);
            w_p3 <= nth(y_g, 3'd3);
            w_pl <= nlast(y_g);

            // ---- L ----
            if (w_v && w_sop) begin                                     // first word: the connection's state
                e_fast <= x_fast;
                e_way  <= bm ? bp_way[bi] : l_way;
                e_rcv  <= x_rcv;
                e_snd  <= bm ? bp_snd[bi] : l_snd;
                car_d  <= x_line[247:0];
                car_n  <= x_line[260:256];
            end else if (w_v) begin
                car_d <= car_d_nx;
                car_n <= car_n_nx;
            end
            if (l_done) begin                                           // last word: the state frames behind will see
                bp_v <= {bp_v[6:0], 1'b1};
                for (k = 7; k >= 1; k = k - 1) begin
                    bp_key[k] <= bp_key[k-1]; bp_way[k] <= bp_way[k-1]; bp_rcv[k] <= bp_rcv[k-1]; bp_snd[k] <= bp_snd[k-1]; bp_line[k] <= bp_line[k-1];
                end
                bp_key[0] <= l_key; bp_way[0] <= e_way; bp_rcv[0] <= end_rcv; bp_snd[0] <= e_snd; bp_line[0] <= end_line;
            end
        end
        if (flush_f) begin
            for (k = 1; k <= 9; k = k + 1) fv[k] <= 1'b0;
            pr_v <= 1'b0; p4_v <= 1'b0; x_v <= 1'b0; y_v <= 1'b0; w_v <= 1'b0;
        end

        // ---- lines, tags and tokens: F13 and the decoder stages ----
        if (den) begin
            ln_v <= 3'd0;
            tk_v[0] <= 1'b0;
            if (fen && w_pay && !ev_l) begin
                ln_v <= {w_c >= 3'd3, w_c >= 3'd2, w_c >= 3'd1};
                ln_d[0] <= keep(w_app[255:0], la_n6);
                ln_n[0] <= la_n6;
                ln_d[1] <= keep(w_d >> {w_p1n, 3'b000}, lb_n6);
                ln_n[1] <= lb_n6;
                ln_d[2] <= keep(w_d >> {w_p2n, 3'b000}, lc_n6);
                ln_n[2] <= lc_n6;
            end
            tg[0] <= l_sa;
            if (l_done) begin
                tk_v[0] <= 1'b1;
                tk[0] <= {w_a + 9'd1, thash(l_rip, l_rport, l_is6), e_way,
                          1'b1, l_is6, l_rip, l_rport, end_rcv, e_snd, end_line, l_plen, l_rmac};
            end
            for (k = 1; k <= 6; k = k + 1) begin
                tg[k] <= tg[k-1];
                tk_v[k] <= tk_v[k-1];
                tk[k] <= tk[k-1];
            end
            // pixels
            for (k = 0; k < 3; k = k + 1) begin
                px_v[k] <= dv[k] && dok[k] && !dskip[k];
                px_x[16*k +: 16] <= dx[16*k +: 16];
                px_y[16*k +: 16] <= dy[16*k +: 16];
                px_rgb[24*k +: 24] <= drgb[24*k +: 24];
            end
            c_px <= c_px + {30'd0, dv[0] && dok[0] && !dskip[0]} + {30'd0, dv[1] && dok[1] && !dskip[1]} + {30'd0, dv[2] && dok[2] && !dskip[2]};
            // commit
            if (commit) begin
                cp <= ck[TW-1 -: 9];
                c_bytes <= c_bytes + {16'd0, ck_plen};
                if (ck_plen != 16'd0) begin
                    f_twe  <= 1'b1;
                    f_widx <= ck[TW-10 -: IW];
                    f_tway <= ck[64 + EW];
                    f_twd  <= ck_e;
                end
            end
        end
        if (ev_d) begin
            ln_v <= 3'd0;
            for (k = 0; k <= 6; k = k + 1) tk_v[k] <= 1'b0;
        end
        // tcpslow's pixel goes out on lane 0 (the streaming path is empty while it works)
        if (s_pxv) begin
            px_v[0] <= 1'b1;
            px_x[15:0] <= s_pxx;
            px_y[15:0] <= s_pxy;
            px_rgb[23:0] <= s_pxrgb;
        end

        // ---- modes ----
        case (mode)
            M_FAST: if (ev_l || ev_d) begin
                rp   <= ev_d ? tg[6] : l_sa;
                mode <= M_DRAIN;
            end
            M_DRAIN: begin
                if (ev_d)
                    rp <= tg[6];                                        // an older frame failed in a decoder
                else if (back_idle && !ak_v && es == 3'd0 && !f_ov) begin
                    bp_v   <= 8'd0;
                    sv     <= 1'b0;
                    s_feed <= 1'b1;
                    mode   <= M_SLOW;
                end
            end
            M_SLOW: begin
                sv <= 1'b1;
                if (s_pop) begin
                    rp <= rp + 9'd1;
                    if (rq_eop) begin
                        s_feed <= 1'b0;
                        mode   <= M_SWAIT;
                    end
                end
            end
            M_SWAIT: if (s_at_hdr) begin
                cp   <= rp;
                wic  <= 6'd0;
                mode <= M_FAST;
            end
        endcase
        if (sclr[2] ^ sclr[1]) begin
            c_px <= 32'd0;
            c_bytes <= 32'd0;
        end
    end

    // ------------------------------------------------------------------
    // the sequential engine
    // ------------------------------------------------------------------
    tcpslow #(.NCONN(NCONN), .WINMIN(WINMIN)) slow (
        .clk(clk), .clr(clr), .en(en), .my_mac(my_mac), .my_ip4(my_ip4), .my_ip6(my_ip6), .port(port), .width(width), .height(height),
        .iv(s_iv), .isop(rq_sop), .ieop(rq_eop), .ierr(rq_err), .ilb(rq_lb), .id(rq[255:0]), .irdy(s_irdy),
        .ov(s_ov), .osop(s_osop), .oeop(s_oeop), .olb(s_olb), .od(s_od), .rx_free(rx_free),
        .px_v(s_pxv), .px_x(s_pxx), .px_y(s_pxy), .px_rgb(s_pxrgb), .px_hold(px_hold),
        .rd_req(rd_req), .rd_x(rd_x), .rd_y(rd_y), .rd_v(rd_v), .rd_rgb(rd_rgb),
        .n_syn(n_syn), .n_px(s_npx), .n_bytes(s_nbytes),
        .t_idx(s_tidx), .q0(q0), .q1(q1), .t_we(s_twe), .t_way(s_tway), .t_wd(s_twd), .at_hdr(s_at_hdr));
    assign ov = s_ov || f_ov;
    assign osop = s_ov ? s_osop : f_osop;
    assign oeop = s_ov ? s_oeop : f_oeop;
    assign olb = s_ov ? s_olb : f_olb;
    assign od = s_ov ? s_od : f_od;
    assign n_px = s_npx + c_px;
    assign n_bytes = s_nbytes + c_bytes;
endmodule
