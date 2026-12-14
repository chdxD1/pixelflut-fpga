// SPDX-License-Identifier: MIT
// =====================================================================================================================
// tcpslow.v - the sequential TCP engine: one segment at a time, everything TCP can ask for (QSFP TX clock)
//
// tcpeng.v streams the common case (in-order segments of plain "PX x y colour" lines) at one frame word per clock
// and hands every other frame to this engine: SYN, FIN, RST, out-of-order data, unknown connections, and any
// segment with a line that is not a pixel write (pixel read, SIZE, HELP, long or malformed text). The engine takes
// the frame from tcpeng's rewind buffer, shares the connection table with the streaming path (tcpeng holds the RAM)
// and is alone on the table, the pixel output and the reply output while it works.
//
// Scope: NCONN connections, IPv4 and IPv6, in-order data only. A segment whose sequence number is not the next
// expected one is answered with a duplicate ACK and dropped (the sender retransmits). Our own data (responses) is
// sent once and never retransmitted. The payload moves in 32-byte pieces and a whole "PX x y colour" line is
// decoded per clock: a 1460-byte segment costs about 130 clocks. The advertised window follows the free space of
// the frame FIFO in front of the engine, and the engine stops taking lines while the pixel FIFO behind it is
// nearly full, so pixels that were acknowledged are never dropped.
//
// Commands (one per line, "\n" terminated):
//   PX <x> <y> <rrggbb>     set a pixel          PX <x> <y> <rrggbbaa>   the same, skipped when aa = 00
//   PX <x> <y> <gg>         set a grey pixel     PX <x> <y>              -> "PX <x> <y> <rrggbb>" read from the canvas
//   SIZE                    -> "SIZE <w> <h>"                               (no answer outside the canvas)
//   HELP                    -> a short text
// A segment's responses are collected in a 256-byte buffer and sent with its ACK; responses beyond that are dropped.
//
// Payload path (state PAY):
//   feeder     frame words that hold payload -> payload moved to byte 0 -> pieces of up to 32 bytes with their
//              newline flags
//   window     64 bytes: a piece is appended while 32 or fewer bytes wait; otherwise the bytes up to the first
//              newline leave as one line (a line of 32 bytes or more is discarded up to its newline)
//   decoder    px_line (pxline.v), six register stages -> one pixel
//   slow path  every other line (pixel read, SIZE, HELP, anything unusual) goes through a small FIFO to a
//              byte-per-clock command parser, which also writes the response text. Line extraction
//              pauses while such a line is pending, so the order of responses is kept; a pixel written by a
//              line that needed the slow path may be painted after pixels of up to six later lines.
// The unfinished line at the end of a segment (fewer than 32 bytes) is kept per connection and put back into the
// window when the connection's next segment arrives.
//
// Segment processing (one segment at a time; the input FIFO holds whole frames):
//   HDR     collect the first three words (96 bytes: all fixed header fields of both IP versions)
//   PARSE   register the fields           LOOK    read the connection table, compare
//   DECIDE  SYN: (re)open a connection, answer SYN+ACK | RST: close | in order: parse payload, ACK (+FIN: FIN+ACK, close)
//           | out of order: duplicate ACK | unknown connection with data: RST
//   PAY     the payload path above        DRAIN   pop the rest of the frame
//   COMMIT  on a good FCS write the table entry and start the reply
//   R1..R3  window and checksums          EMIT    a reply without text: the header in two or three words; with
//                                                 text: header + response buffer byte by byte
// Nothing is committed for a frame with a bad FCS (pixels it painted stay painted).
//
//
// Connection table (in tcpeng.v): block RAM, two ways of NCONN / 2 entries, indexed by a hash of the remote address
// and port. An entry holds valid, v6, remote address / port, rcv_nxt, snd_nxt and the unfinished line. A SYN takes
// the way that matches (reopen), else a free way, else it replaces one of the two connections of its index
// (alternating). Entries are freed by FIN and RST only; a connection that just goes silent keeps its entry until it
// is replaced.
// =====================================================================================================================
module tcpslow #(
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
    output reg          ov = 1'b0, osop = 1'b0, oeop = 1'b0,
    output reg  [5:0]   olb = 6'd0,
    output reg  [255:0] od = 256'd0,
    input  wire [16:0]  rx_free,                // free words in the input frame FIFO (for the advertised window)
    // pixels to px_in
    output reg          px_v = 1'b0,
    output reg  [15:0]  px_x = 16'd0, px_y = 16'd0,
    output reg  [23:0]  px_rgb = 24'd0,
    input  wire         px_hold,                // the pixel FIFO is nearly full: take no more lines
    // canvas read-back: a request, answered within 2048 clocks (never, for a position outside the canvas)
    output reg          rd_req = 1'b0,
    output reg  [15:0]  rd_x = 16'd0, rd_y = 16'd0,
    input  wire         rd_v,
    input  wire [23:0]  rd_rgb,
    output wire [31:0]  n_syn, n_px, n_bytes,   // connections opened, pixels set, payload bytes parsed
    // connection table (the RAM is in tcpeng.v): index, the two ways read at that index a clock later, write
    output wire [$clog2(NCONN)-2:0] t_idx,
    input  wire [472:0] q0, q1,
    output wire         t_we, t_way,
    output wire [472:0] t_wd,
    output wire         at_hdr                  // waiting for a frame: the last one is completely done
);
    localparam IW = $clog2(NCONN) - 1;          // index bits of one way

    // ------------------------------------------------------------------
    // helpers
    // ------------------------------------------------------------------
    function [15:0]  w16;  input [15:0]  v; begin w16 = {v[7:0], v[15:8]}; end endfunction
    function [31:0]  w32;  input [31:0]  v; begin w32 = {v[7:0], v[15:8], v[23:16], v[31:24]}; end endfunction
    function [47:0]  w48;  input [47:0]  v; begin w48 = {v[7:0], v[15:8], v[23:16], v[31:24], v[39:32], v[47:40]}; end endfunction
    function [127:0] w128; input [127:0] v; integer i; begin for (i = 0; i < 16; i = i + 1) w128[8*i +: 8] = v[8*(15-i) +: 8]; end endfunction
    function [23:0]  s128; input [127:0] v; integer i; begin s128 = 24'd0; for (i = 0; i < 8; i = i + 1) s128 = s128 + v[16*i +: 16]; end endfunction
    function [15:0]  fold; input [23:0] v; reg [16:0] f; begin f = {1'b0, v[15:0]} + {9'd0, v[23:16]}; fold = f[15:0] + {15'd0, f[16]}; end endfunction

    // ------------------------------------------------------------------
    // response templates: 0x01 / 0x02 are replaced by the decimal values A / B, 0x03 by the colour C as six hex
    // digits, 0x00 ends a template
    // ------------------------------------------------------------------
    localparam        TL = 128;
    localparam [8*TL-1:0] TROM = {"PX ", 8'h01, " ", 8'h02, " ", 8'h03, "\n", 8'h00,              // 0: 10 bytes
                                  "SIZE ", 8'h01, " ", 8'h02, "\n", 8'h00,                          // 10: 10 bytes
                                  "PX x y rrggbb[aa]: set a pixel\nPX x y: get a pixel\nSIZE: canvas size\n", 8'h00,    // 20: 70 bytes
                                  {(TL - 10 - 10 - 70){8'h00}}};
    localparam [6:0]  T_PX = 7'd0, T_SIZE = 7'd10, T_HELP = 7'd20;
    function [7:0] trom; input [6:0] a; begin trom = TROM[8*(TL-1-a) +: 8]; end endfunction

    // connection table entry: {valid, v6, remote address, remote port, rcv_nxt, snd_nxt, unfinished line
    // {discarding, byte count, 32 bytes}}
    localparam       EW = 1 + 1 + 128 + 16 + 32 + 32 + 263;

    // ------------------------------------------------------------------
    // state
    // ------------------------------------------------------------------
    localparam [3:0] S_HDR = 4'd0, S_PARSE = 4'd1, S_LOOK = 4'd2, S_DECIDE = 4'd3, S_PAY = 4'd4, S_DRAIN = 4'd5, S_COMMIT = 4'd6,
                     S_R1 = 4'd7, S_R2 = 4'd8, S_R3 = 4'd9, S_EMIT = 4'd10, S_LOOK2 = 4'd11;
    reg  [3:0]   st = S_HDR;
    // the frame
    reg  [767:0] hw = 768'd0;                    // header words 0..2
    reg  [1:0]   hcnt = 2'd0;                    // header words stored
    reg  [5:0]   lastlb = 6'd0;                  // valid bytes in the frame's last word
    reg          f_eop = 1'b0, f_err = 1'b0;     // the frame's last word has been taken / it was flagged bad
    // parsed fields
    reg          forus = 1'b0, is6 = 1'b0;
    reg  [127:0] rip = 128'd0;
    reg  [15:0]  rport = 16'd0;
    reg  [47:0]  rmac = 48'd0;
    reg  [31:0]  seq = 32'd0, ack = 32'd0;
    reg  [5:0]   flags = 6'd0;
    reg  [11:0]  poff = 12'd0;                   // frame offset of the payload
    reg  [15:0]  plen = 16'd0;                   // payload length
    wire         f_fin = flags[0], f_syn = flags[1], f_rst = flags[2], f_ack = flags[4];
    // lookup result
    reg          hit = 1'b0;                     // the segment belongs to a connection in the table
    reg          way = 1'b0;                     // its way; for a SYN the way to write
    reg          full = 1'b0;                    // no match and both ways hold other connections
    reg          rr = 1'b0;                      // way a SYN replaces next when its index is full
    reg  [31:0]  e_rcv = 32'd0, e_snd = 32'd0;   // the connection's entry
    reg  [262:0] e_line = 263'd0;
    // working copy of the connection for this segment
    reg          w_wr = 1'b0, w_valid = 1'b0;    // write the table entry at commit / its valid bit then
    reg  [31:0]  w_rcv = 32'd0, w_snd = 32'd0;
    reg  [15:0]  win = 16'hFFFF;                 // window of the reply being built
    reg  [3:0]   pst = 4'd0, pn = 4'd0;
    reg  [15:0]  pxx = 16'd0, pyy = 16'd0;
    reg  [31:0]  pc = 32'd0;
    reg          inorder = 1'b0;                 // the payload is being parsed
    // reply
    localparam [2:0] K_NONE = 3'd0, K_SYNACK = 3'd1, K_ACK = 3'd2, K_FINACK = 3'd3, K_RST = 3'd4;
    reg  [2:0]   rk = K_NONE;
    reg  [31:0]  r_seq = 32'd0, r_ack = 32'd0;
    reg  [31:0]  iss = 32'h1000_0000;            // initial send sequence numbers: a free-running counter
    // payload feeder
    reg          x_v = 1'b0;                     // a frame word taken from the input FIFO waits for the feeder
    reg  [255:0] x_d = 256'd0;
    reg          x_eop = 1'b0;
    reg  [5:0]   x_lb = 6'd0;
    reg          g_v = 1'b0;                     // the next frame word, its payload moved to byte 0, waits to be cut into a piece
    reg  [255:0] g_d = 256'd0;
    reg  [5:0]   g_av = 6'd0;                    // frame bytes it holds
    reg          g_end = 1'b0;                   // the frame has no more words
    reg  [6:0]   fword = 7'd0;                   // frame word the next piece comes from
    reg  [4:0]   foff = 5'd0;                    // first payload byte in that word
    reg  [15:0]  remain = 16'd0;                 // payload bytes not yet fed
    reg          c_v = 1'b0;                     // a piece waits for the window
    reg  [255:0] c_d = 256'd0;                   // its bytes, left-aligned, zero beyond c_n
    reg  [31:0]  c_nl = 32'd0;                   // its newline flags
    reg  [5:0]   c_n = 6'd0;                     // its length
    // window
    reg  [511:0] wd = 512'd0;                    // waiting bytes, zero beyond wn
    reg  [63:0]  wnl = 64'd0;                    // newline flags of the waiting bytes
    reg  [6:0]   wn = 7'd0;
    reg          wskip = 1'b0;                   // discarding an overlong line up to its newline
    // line decoder (px_line) and slow path
    reg          l0_v = 1'b0;                    // a line leaves the window
    reg  [255:0] l0_d = 256'd0;
    reg  [5:0]   l0_n = 6'd0;                    // its length without the newline
    wire         dv, dok, dskip, dbusy;          // decoder output: a line, it is a pixel write, alpha 00
    wire [15:0]  dx, dy;
    wire [23:0]  drgb;
    wire [255:0] dd;
    wire [5:0]   dn;
    reg  [261:0] sq [0:7];                       // slow path FIFO: {length, line}
    reg  [3:0]   sq_w = 4'd0, sq_r = 4'd0;
    reg          sw_run = 1'b0;                  // the slow path is walking a line
    reg  [255:0] sl_d = 256'd0;                  // its bytes still to walk, the next one in [7:0]
    reg  [5:0]   sl_n = 6'd0;                    // their number; at 0 the newline is next
    // response buffer and text generator
    reg  [7:0]   rb [0:255];
    reg  [8:0]   rlen = 9'd0;
    reg  [23:0]  psum = 24'd0;                   // one's complement sum of the response bytes
    localparam [2:0] E_IDLE = 3'd0, E_CHAR = 3'd1, E_BCD = 3'd2, E_DIG = 3'd3, E_RDW = 3'd4, E_HEX = 3'd5;
    reg  [2:0]   es = E_IDLE;
    reg  [23:0]  eC = 24'd0;                     // colour read back
    reg  [11:0]  ewait = 12'd0;                  // read-back timeout: 4096 clocks, twice what the canvas takes at most
    reg  [6:0]   ea = 7'd0;                      // template address
    reg  [15:0]  eA = 16'd0, eB = 16'd0, ebin = 16'd0;
    reg  [19:0]  bcd = 20'd0;
    reg  [4:0]   ecnt = 5'd0;
    reg  [2:0]   edig = 3'd0;
    reg          enz = 1'b0;                     // a non-zero digit has been printed
    // counters
    reg  [31:0]  c_syn = 32'd0, c_px = 32'd0, c_bytes = 32'd0;
    reg  [2:0]   sclr = 3'd0;

    // ------------------------------------------------------------------
    // header field extraction (from hw, big-endian fields)
    // ------------------------------------------------------------------
    function [7:0]  HB;  input [6:0] i; begin HB = hw[8*i +: 8]; end endfunction
    function [15:0] H16; input [6:0] i; begin H16 = {hw[8*i +: 8], hw[8*(i+1) +: 8]}; end endfunction
    function [31:0] H32; input [6:0] i; begin H32 = {hw[8*i +: 8], hw[8*(i+1) +: 8], hw[8*(i+2) +: 8], hw[8*(i+3) +: 8]}; end endfunction
    function [127:0] H128; input [6:0] i; integer k; begin H128 = 128'd0; for (k = 0; k < 16; k = k + 1) H128 = (H128 << 8) | hw[8*(i+k) +: 8]; end endfunction
    reg          p_v4, p_v6;
    reg  [3:0]   p_doff;
    reg  [15:0]  p_tlen;                         // TCP header + payload length
    always @(hw or my_ip4 or my_ip6 or port) begin
        p_v4   = (H16(7'd12) == 16'h0800) && (HB(7'd14) == 8'h45) && (HB(7'd23) == 8'd6) && (H32(7'd30) == my_ip4) && (H16(7'd36) == port);
        p_v6   = (H16(7'd12) == 16'h86DD) && (HB(7'd20) == 8'd6) && (H128(7'd38) == my_ip6) && (H16(7'd56) == port);
        p_doff = p_v6 ? HB(7'd66) >> 4 : HB(7'd46) >> 4;
        p_tlen = p_v6 ? H16(7'd18) : H16(7'd16) - 16'd20;
    end

    integer      li;

    // ------------------------------------------------------------------
    // reply header (wire order) and checksums
    // ------------------------------------------------------------------
    reg          r6 = 1'b0;                      // the reply is IPv6
    wire         r_syn = (rk == K_SYNACK);
    wire [5:0]   r_flags = (rk == K_SYNACK) ? 6'h12 : (rk == K_FINACK) ? 6'h11 : (rk == K_RST) ? 6'h14 : (rlen != 9'd0) ? 6'h18 : 6'h10;
    wire [15:0]  r_tlen = (r_syn ? 16'd24 : 16'd20) + {7'd0, rlen};         // TCP header + payload
    wire [15:0]  r_mss = r6 ? 16'd1440 : 16'd1460;
    reg  [23:0]  sL = 24'd0, sR = 24'd0, sT = 24'd0, tot4 = 24'd0, totT = 24'd0;
    reg  [15:0]  ck4 = 16'd0, ckT = 16'd0;
    wire [15:0]  r_len4 = r_tlen + 16'd20;                                  // IPv4 total length
    wire [111:0] h_eth = {r6 ? 16'hDD86 : 16'h0008, w48(my_mac), w48(rmac)};
    wire [159:0] h_ip4 = {w32(rip[31:0]), w32(my_ip4), w16(ck4), 16'h0640, 16'h0040, 16'h0000, w16(r_len4), 16'h0045};
    wire [319:0] h_ip6 = {w128(rip), w128(my_ip6), 8'd64, 8'h06, w16(r_tlen), 32'h0000_0060};
    wire [191:0] h_tcp = {w16(r_mss), 16'h0402, 16'h0000, w16(ckT), w16(win), 2'b00, r_flags, r_syn ? 8'h60 : 8'h50,
                          w32(r_ack), w32(r_seq), w16(rport), w16(port)};
    wire [623:0] hdr = r6 ? {h_tcp, h_ip6, h_eth} : {160'd0, h_tcp, h_ip4, h_eth};
    wire [6:0]   hlen = 7'd14 + (r6 ? 7'd40 : 7'd20) + (r_syn ? 7'd24 : 7'd20);
    reg  [9:0]   ei = 10'd0;                     // byte being emitted
    wire [9:0]   etot = {3'd0, hlen} + {1'b0, rlen};
    wire [7:0]   ebyte = (ei < {3'd0, hlen}) ? hdr[8*ei[6:0] +: 8] : rb[ei - {3'd0, hlen}];
    wire [767:0] hdrw = {144'd0, hdr};          // the header as three words
    wire [1:0]   hlast = (hlen > 7'd64) ? 2'd2 : 2'd1;      // its last word

    // ------------------------------------------------------------------
    // helpers of the payload path
    // ------------------------------------------------------------------
    function        isdig; input [7:0] b; begin isdig = (b[7:4] == 4'h3) && (b[3:0] <= 4'd9); end endfunction
    function        ishex; input [7:0] b; begin ishex = isdig(b) || (b >= "a" && b <= "f") || (b >= "A" && b <= "F"); end endfunction
    function [3:0]  hexv;  input [7:0] b; begin hexv = isdig(b) ? b[3:0] : b[3:0] + 4'd9; end endfunction
    function [4:0]  ctz32; input [31:0] v; integer k; begin ctz32 = 5'd0; for (k = 31; k >= 0; k = k - 1) if (v[k]) ctz32 = k[4:0]; end endfunction
    function [255:0] keep; input [255:0] d; input [5:0] n; integer k; begin        // the first n bytes, zeros after them
        for (k = 0; k < 32; k = k + 1) keep[8*k +: 8] = (k < n) ? d[8*k +: 8] : 8'h00;
    end endfunction
    function [31:0] nlflags; input [255:0] d; integer k; begin
        for (k = 0; k < 32; k = k + 1) nlflags[k] = (d[8*k +: 8] == 8'h0A);
    end endfunction
    // ------------------------------------------------------------------
    // feeder: the frame word the next piece comes from
    // ------------------------------------------------------------------
    wire         f_hw   = (fword < {5'd0, hcnt});                       // one of the stored header words
    wire [255:0] f_src  = f_hw ? hw[256*fword[1:0] +: 256] : x_d;
    wire         f_last = f_hw ? (f_eop && fword == {5'd0, hcnt} - 7'd1) : x_eop;
    wire [5:0]   f_wb   = !f_last ? 6'd32 : f_hw ? lastlb : x_lb;       // frame bytes in that word
    wire [5:0]   f_av   = (f_wb > {1'b0, foff}) ? f_wb - {1'b0, foff} : 6'd0;
    wire [255:0] f_sh   = f_src >> {foff, 3'b000};
    wire         g_want = (st == S_PAY) && !g_v && !g_end;
    wire [5:0]   f_take = (remain < {10'd0, g_av}) ? remain[5:0] : g_av;         // bytes of the staged word that are payload
    wire         f_want = (st == S_PAY) && !c_v && (remain != 16'd0);
    // frame words beyond the header are first copied from the input FIFO into x_ (nothing but registers behind the
    // FIFO's RAM), while payload is still expected
    wire         f_pop  = (st == S_PAY) && !x_v && !f_eop && (remain != 16'd0);
    assign       irdy = (st == S_HDR) || f_pop || (st == S_DRAIN && !f_eop);

    // ------------------------------------------------------------------
    // window: first newline; slow path: head line and its current byte
    // ------------------------------------------------------------------
    wire         w_found = |wnl[31:0];
    wire [4:0]   w_p = ctz32(wnl[31:0]);                                // length of the first line
    wire [5:0]   w_p1 = {1'b0, w_p} + 6'd1;
    wire [261:0] sq_h = sq[sq_r[2:0]];
    wire         sq_ne = (sq_r != sq_w);
    wire         slow_pend = sq_ne || sw_run || (es != E_IDLE);
    wire         pipe_busy = l0_v || dbusy;
    localparam [3:0] L_START = 4'd0, L_P = 4'd1, L_PX = 4'd2, L_X = 4'd3, L_Y = 4'd4, L_C = 4'd5, L_S1 = 4'd6, L_S2 = 4'd7, L_S3 = 4'd8,
                     L_SE = 4'd9, L_H1 = 4'd10, L_H2 = 4'd11, L_H3 = 4'd12, L_HE = 4'd13, L_SKIP = 4'd14;
    wire         s_end = (sl_n == 6'd0);                                // all bytes walked: the newline is next
    wire [7:0]   c = s_end ? 8'h0A : sl_d[7:0];
    wire         c_dig = isdig(c);
    wire         c_hex = ishex(c);
    wire [3:0]   c_val = hexv(c);

    px_line dec (.clk(clk), .en(1'b1), .clr(1'b0), .i_v(l0_v), .i_d(l0_d), .i_n(l0_n),
                 .o_v(dv), .o_ok(dok), .o_skip(dskip), .o_x(dx), .o_y(dy), .o_rgb(drgb), .o_d(dd), .o_n(dn), .busy(dbusy));

    wire [3:0]   bcd4 = bcd[19:16];
    // double dabble step: add 3 to every digit >= 5, then shift in the next bit
    function [19:0] dabble; input [19:0] b; input in; integer k; reg [19:0] t; begin
        t = b;
        for (k = 0; k < 5; k = k + 1) if (t[4*k +: 4] >= 4'd5) t[4*k +: 4] = t[4*k +: 4] + 4'd3;
        dabble = {t[18:0], in};
    end endfunction

    // connection table access: index from the registered remote address and port
    function [IW-1:0] thash; input [127:0] a; input [15:0] p; input v6; integer k; reg [31:0] f; begin
        f = {p, p[7:0], p[15:8]} ^ {31'd0, v6};
        for (k = 0; k < 4; k = k + 1) f = f ^ a[32*k +: 32];
        f = f ^ (f >> 11) ^ (f >> 22);
        thash = f[IW-1:0];
    end endfunction
    assign        t_idx = thash(rip, rport, is6);
    wire [144:0]  t_key = {is6, rip, rport};
    wire          m0 = q0[EW-1] && (q0[EW-2 -: 145] == t_key);
    wire          m1 = q1[EW-1] && (q1[EW-2 -: 145] == t_key);
    assign        t_we = (st == S_COMMIT) && !f_err && w_wr;
    assign        t_way = way;
    assign        at_hdr = (st == S_HDR);
    assign        t_wd = {w_valid && !(inorder && f_fin), is6, rip, rport,
                          inorder ? w_rcv + {16'd0, plen} + {31'd0, f_fin} : w_rcv,
                          inorder ? w_snd + {23'd0, rlen} : w_snd,
                          inorder ? {wskip, wn[5:0], wd[255:0]} : 263'd0};
    // advertised window: an eighth of three quarters of the free FIFO bytes beyond the 512 words a frame needs to be
    // admitted, at most 65535, at least WINMIN. The connections are not counted: many busy ones overbook the FIFO,
    // frames it then refuses are not acknowledged and come again.
    wire [16:0]  wf_w = (rx_free > 17'd640) ? rx_free - 17'd640 : 17'd0;
    wire [21:0]  wf_b = {wf_w, 4'd0} + {1'b0, wf_w, 3'd0};
    wire [21:0]  wf_c = wf_b >> 3;
    wire [15:0]  win_next = (|wf_c[21:16]) ? 16'hFFFF : (wf_c[15:0] < WINMIN) ? WINMIN : wf_c[15:0];

    task respond; input [6:0] tmpl; input [15:0] a; input [15:0] b; begin
        ea <= tmpl;
        eA <= a;
        eB <= b;
        es <= E_CHAR;
    end endtask
    task putc; input [7:0] ch; begin
        if (!rlen[8]) begin
            rb[rlen[7:0]] <= ch;
            rlen <= rlen + 9'd1;
            psum <= psum + (rlen[0] ? {16'd0, ch} : {8'd0, ch, 8'd0});
        end
    end endtask

    always @(posedge clk) begin
        sclr <= {sclr[1:0], clr};
        iss <= iss + 32'd64;
        ov <= 1'b0;
        px_v <= 1'b0;
        rd_req <= 1'b0;

        // ---- line decoder output: the pixel, or the line goes to the slow path ----
        l0_v <= 1'b0;
        if (dv) begin
            if (dok) begin
                if (!dskip) begin
                    px_v <= 1'b1;
                    px_x <= dx;
                    px_y <= dy;
                    px_rgb <= drgb;
                    c_px <= c_px + 32'd1;
                end
            end
            else begin
                sq[sq_w[2:0]] <= {dn, dd};
                sq_w <= sq_w + 4'd1;
            end
        end

        case (st)
            // ---- collect the header words ----
            S_HDR: if (iv) begin
                if (isop) begin
                    hw <= {512'd0, id};
                    hcnt <= 2'd1;
                end
                else begin
                    hw[256*hcnt +: 256] <= id;
                    hcnt <= hcnt + 2'd1;
                end
                f_eop <= ieop;
                f_err <= ierr;
                lastlb <= ilb;
                if (ieop || (!isop && hcnt == 2'd2)) st <= S_PARSE;
            end
            // ---- register the fields ----
            S_PARSE: begin
                forus <= en && (p_v4 || p_v6) && (p_doff >= 4'd5) && (p_tlen >= {10'd0, p_doff, 2'b00});
                is6   <= p_v6;
                rip   <= p_v6 ? H128(7'd22) : {96'd0, H32(7'd26)};
                rport <= p_v6 ? H16(7'd54) : H16(7'd34);
                rmac  <= {HB(7'd6), HB(7'd7), HB(7'd8), HB(7'd9), HB(7'd10), HB(7'd11)};
                seq   <= p_v6 ? H32(7'd58) : H32(7'd38);
                ack   <= p_v6 ? H32(7'd62) : H32(7'd42);
                flags <= p_v6 ? HB(7'd67) : HB(7'd47);
                poff  <= (p_v6 ? 12'd54 : 12'd34) + {6'd0, p_doff, 2'b00};
                plen  <= p_tlen - {10'd0, p_doff, 2'b00};
                st <= S_LOOK;
            end
            // ---- connection table: the index is on the RAM address now, the two entries arrive in LOOK2 ----
            S_LOOK: st <= S_LOOK2;
            S_LOOK2: begin
                hit <= m0 || m1;
                way <= m1 ? 1'b1 : m0 ? 1'b0 : !q0[EW-1] ? 1'b0 : !q1[EW-1] ? 1'b1 : rr;
                full <= !m0 && !m1 && q0[EW-1] && q1[EW-1];
                e_rcv <= m1 ? q1[326:295] : q0[326:295];
                e_snd <= m1 ? q1[294:263] : q0[294:263];
                e_line <= m1 ? q1[262:0] : q0[262:0];
                st <= S_DECIDE;
            end
            // ---- what to do with the segment ----
            S_DECIDE: begin
                w_wr <= 1'b0;
                w_valid <= 1'b1;
                rk <= K_NONE;
                inorder <= 1'b0;
                rlen <= 9'd0;
                psum <= 24'd0;
                r6 <= is6;
                fword <= poff[11:5];
                foff <= poff[4:0];
                remain <= plen;
                c_v <= 1'b0;
                x_v <= 1'b0;
                g_v <= 1'b0;
                g_end <= 1'b0;
                wd <= 512'd0;                       // window: empty, or the connection's unfinished line (below)
                wnl <= 64'd0;
                wn <= 7'd0;
                wskip <= 1'b0;
                st <= S_DRAIN;
                if (!forus) begin
                end
                else if (f_rst) begin
                    if (hit) begin
                        w_wr <= 1'b1;
                        w_valid <= 1'b0;
                    end
                end
                else if (f_syn && !f_ack) begin
                    // open (or reopen) a connection: its own way, a free way, or in turn one of the two others
                    if (full) rr <= ~rr;
                    w_wr <= 1'b1;
                    w_rcv <= seq + 32'd1;
                    w_snd <= iss + 32'd1;
                    rk <= K_SYNACK;
                    r_seq <= iss;
                    r_ack <= seq + 32'd1;
                    c_syn <= c_syn + 32'd1;
                end
                else if (hit) begin
                    w_rcv <= e_rcv;
                    w_snd <= e_snd;
                    r_seq <= e_snd;
                    r_ack <= e_rcv;
                    wd[255:0] <= e_line[255:0];
                    wn <= {1'b0, e_line[261:256]};
                    wskip <= e_line[262];
                    if (seq == e_rcv) begin
                        if (plen != 16'd0 || f_fin) begin
                            w_wr <= 1'b1;
                            inorder <= 1'b1;
                            st <= S_PAY;
                        end
                    end
                    else if (plen != 16'd0 || f_fin) rk <= K_ACK;       // out of order: duplicate ACK
                end
                else if (plen != 16'd0) begin
                    rk <= K_RST;                                        // data for a connection we do not know
                    r_seq <= ack;
                    r_ack <= seq + {16'd0, plen};
                end
            end
            // ---- payload walk ----
            S_PAY: begin
                if (es != E_IDLE) begin
                    // response text generation
                    case (es)
                        E_CHAR: begin
                            ea <= ea + 7'd1;
                            if (trom(ea) == 8'h00) es <= E_IDLE;
                            else if (trom(ea) == 8'h03) begin
                                ecnt <= 5'd0;
                                es <= E_HEX;
                            end
                            else if (trom(ea) == 8'h01 || trom(ea) == 8'h02) begin
                                ebin <= (trom(ea) == 8'h01) ? eA : eB;
                                bcd <= 20'd0;
                                ecnt <= 5'd0;
                                es <= E_BCD;
                            end
                            else putc(trom(ea));
                        end
                        E_BCD: begin
                            bcd <= dabble(bcd, ebin[15]);
                            ebin <= {ebin[14:0], 1'b0};
                            ecnt <= ecnt + 5'd1;
                            if (ecnt == 5'd15) begin
                                edig <= 3'd0;
                                enz <= 1'b0;
                                es <= E_DIG;
                            end
                        end
                        E_DIG: begin                                    // five digits, leading zeros skipped
                            if (bcd4 != 4'd0 || enz || edig == 3'd4) begin
                                putc({4'h3, bcd4});
                                enz <= 1'b1;
                            end
                            bcd <= {bcd[15:0], 4'd0};
                            edig <= edig + 3'd1;
                            if (edig == 3'd4) es <= E_CHAR;
                        end
                        E_RDW: begin                                    // wait for the canvas; no answer = outside the canvas
                            ewait <= ewait + 12'd1;
                            if (rd_v) begin
                                eC <= rd_rgb;
                                ea <= T_PX;
                                es <= E_CHAR;
                            end
                            else if (&ewait) es <= E_IDLE;
                        end
                        E_HEX: begin                                    // six hex digits
                            putc((eC[23:20] < 4'd10) ? {4'h3, eC[23:20]} : 8'h57 + {4'd0, eC[23:20]});
                            eC <= {eC[19:0], 4'd0};
                            ecnt <= ecnt + 5'd1;
                            if (ecnt == 5'd5) es <= E_CHAR;
                        end
                        default: es <= E_IDLE;
                    endcase
                end
                else if (sw_run) begin
                    // slow path: one byte of the head line per clock through the command parser, then its newline
                    sl_d <= sl_d >> 8;
                    sl_n <= sl_n - 6'd1;
                    if (s_end) sw_run <= 1'b0;
                    if (c == "\n") begin
                        pst <= L_START;
                        case (pst)
                            L_Y: if (pn != 4'd0) begin                  // read a pixel: ask the canvas, then answer
                                rd_req <= 1'b1;
                                rd_x <= pxx;
                                rd_y <= pyy;
                                eA <= pxx;
                                eB <= pyy;
                                ewait <= 12'd0;
                                es <= E_RDW;
                            end
                            L_C: if (pn == 4'd6 || (pn == 4'd8 && pc[7:0] != 8'h00) || pn == 4'd2) begin
                                px_v <= 1'b1;
                                px_x <= pxx;
                                px_y <= pyy;
                                px_rgb <= (pn == 4'd6) ? pc[23:0] : (pn == 4'd8) ? pc[31:8] : {3{pc[7:0]}};
                                c_px <= c_px + 32'd1;
                            end
                            L_SE: respond(T_SIZE, width, height);
                            L_HE: respond(T_HELP, 16'd0, 16'd0);
                            default: ;
                        endcase
                    end
                    else if (c != 8'h0D) begin                           // CR is ignored
                        case (pst)
                            L_START: pst <= (c == "P") ? L_P : (c == "S") ? L_S1 : (c == "H") ? L_H1 : L_SKIP;
                            L_P:     pst <= (c == "X") ? L_PX : L_SKIP;
                            L_PX:    begin pst <= (c == " ") ? L_X : L_SKIP; pxx <= 16'd0; pn <= 4'd0; end
                            L_X:     if (c_dig) begin pxx <= pxx * 16'd10 + {12'd0, c[3:0]}; pn <= 4'd1; end
                                     else begin pst <= (c == " " && pn != 4'd0) ? L_Y : L_SKIP; pyy <= 16'd0; pn <= 4'd0; end
                            L_Y:     if (c_dig) begin pyy <= pyy * 16'd10 + {12'd0, c[3:0]}; pn <= 4'd1; end
                                     else begin pst <= (c == " " && pn != 4'd0) ? L_C : L_SKIP; pc <= 32'd0; pn <= 4'd0; end
                            L_C:     if (c_hex && pn != 4'd8) begin pc <= {pc[27:0], c_val}; pn <= pn + 4'd1; end
                                     else pst <= L_SKIP;
                            L_S1:    pst <= (c == "I") ? L_S2 : L_SKIP;
                            L_S2:    pst <= (c == "Z") ? L_S3 : L_SKIP;
                            L_S3:    pst <= (c == "E") ? L_SE : L_SKIP;
                            L_H1:    pst <= (c == "E") ? L_H2 : L_SKIP;
                            L_H2:    pst <= (c == "L") ? L_H3 : L_SKIP;
                            L_H3:    pst <= (c == "P") ? L_HE : L_SKIP;
                            default: pst <= L_SKIP;
                        endcase
                    end
                end
                else if (sq_ne) begin
                    sw_run <= 1'b1;
                    sl_d <= sq_h[255:0];
                    sl_n <= sq_h[261:256];
                    sq_r <= sq_r + 4'd1;
                    pst <= L_START;
                end

                // feeder: the next piece of payload
                if (f_pop && iv) begin
                    x_v <= 1'b1;
                    x_d <= id;
                    x_eop <= ieop;
                    x_lb <= ilb;
                    f_eop <= ieop;
                    f_err <= ierr;
                end
                // the next frame word, payload at byte 0
                if (g_want) begin
                    if (f_hw || x_v) begin
                        g_v <= 1'b1;
                        g_d <= f_sh;
                        g_av <= f_av;
                        fword <= fword + 7'd1;
                        foff <= 5'd0;
                        if (!f_hw) x_v <= 1'b0;
                    end
                    else if (f_eop) g_end <= 1'b1;
                end
                // a piece: as much of that word as is payload
                if (f_want) begin
                    if (g_v) begin
                        g_v <= 1'b0;
                        c_v <= (f_take != 6'd0);
                        c_d <= keep(g_d, f_take);
                        c_nl <= nlflags(keep(g_d, f_take));
                        c_n <= f_take;
                        remain <= remain - {10'd0, f_take};
                        if (f_take == 6'd0) begin                       // the frame is shorter than its IP length: do not commit
                            f_err <= 1'b1;
                            remain <= 16'd0;
                        end
                    end
                    else if (g_end) begin                               // no frame words left
                        f_err <= 1'b1;
                        remain <= 16'd0;
                    end
                end

                // window: append a piece, or let the first line go
                if (c_v && wn <= 7'd32) begin
                    wd <= wd | ({256'd0, c_d} << {wn, 3'b000});
                    wnl <= wnl | ({32'd0, c_nl} << wn);
                    wn <= wn + {1'b0, c_n};
                    c_v <= 1'b0;
                    c_bytes <= c_bytes + {26'd0, c_n};
                end
                else if (w_found) begin
                    if (wskip || (!px_hold && !slow_pend)) begin
                        l0_v <= !wskip;
                        l0_d <= keep(wd[255:0], {1'b0, w_p});
                        l0_n <= {1'b0, w_p};
                        wskip <= 1'b0;
                        wd <= wd >> {w_p1, 3'b000};
                        wnl <= wnl >> w_p1;
                        wn <= wn - {1'b0, w_p1};
                    end
                end
                else if (wn >= 7'd32) begin                             // 32 bytes without a newline: not a command
                    wskip <= 1'b1;
                    wd <= wd >> 256;
                    wnl <= wnl >> 32;
                    wn <= wn - 7'd32;
                end
                else if (remain == 16'd0 && !c_v && !pipe_busy && !slow_pend) st <= S_DRAIN;
            end
            // ---- rest of the frame ----
            S_DRAIN: begin
                if (f_eop) st <= S_COMMIT;
                else if (iv) begin
                    f_eop <= ieop;
                    f_err <= ierr;
                end
            end
            // ---- commit and reply ----
            S_COMMIT: begin
                st <= S_HDR;
                win <= win_next;
                if (!f_err) begin
                    // the connection's entry is written by the table process (t_we)
                    if (inorder) begin
                        // in-order segment: everything was consumed
                        r_ack <= w_rcv + {16'd0, plen} + {31'd0, f_fin};
                        rk <= f_fin ? K_FINACK : K_ACK;
                    end
                    if (inorder || rk != K_NONE) st <= S_R1;
                end
            end
            S_R1: begin
                sL <= r6 ? s128(my_ip6) : {8'd0, my_ip4[31:16]} + {8'd0, my_ip4[15:0]};
                sR <= r6 ? s128(rip) : {8'd0, rip[31:16]} + {8'd0, rip[15:0]};
                sT <= {8'd0, port} + {8'd0, rport} + {8'd0, r_seq[31:16]} + {8'd0, r_seq[15:0]} + {8'd0, r_ack[31:16]} + {8'd0, r_ack[15:0]}
                      + {8'd0, r_syn ? 8'h60 : 8'h50, 2'b00, r_flags} + {8'd0, win} + 24'd6 + {8'd0, r_tlen}
                      + (r_syn ? 24'h000204 + {8'd0, r_mss} : 24'd0);
                st <= S_R2;
            end
            S_R2: begin
                totT <= sL + sR + sT + {8'd0, fold(psum)};
                tot4 <= 24'h004500 + {8'd0, r_len4} + 24'h004000 + 24'h004006 + sL + sR;
                st <= S_R3;
            end
            S_R3: begin
                ckT <= ~fold(totT);
                ck4 <= ~fold(tot4);
                ei <= 10'd0;
                st <= S_EMIT;
            end
            // ---- reply frame ----
            S_EMIT: if (rlen == 9'd0) begin
                // no response text: the header in whole words
                od <= hdrw[256*ei[1:0] +: 256];
                ov <= 1'b1;
                osop <= (ei[1:0] == 2'd0);
                oeop <= (ei[1:0] == hlast);
                olb <= (ei[1:0] == hlast) ? hlen[5:0] - {ei[0], 5'd0} : 6'd32;
                ei <= ei + 10'd1;
                if (ei[1:0] == hlast) st <= S_HDR;
            end
            else begin
                od[8*ei[4:0] +: 8] <= ebyte;
                ei <= ei + 10'd1;
                if (ei[4:0] == 5'd31 || ei == etot - 10'd1) begin
                    ov <= 1'b1;
                    osop <= (ei[9:5] == 5'd0);
                    oeop <= (ei == etot - 10'd1);
                    olb <= {1'b0, ei[4:0]} + 6'd1;
                end
                if (ei == etot - 10'd1) st <= S_HDR;
            end
            default: st <= S_HDR;
        endcase
        if (sclr[2] ^ sclr[1]) begin
            c_syn <= 32'd0;
            c_px <= 32'd0;
            c_bytes <= 32'd0;
        end
    end
    assign n_syn = c_syn;
    assign n_px = c_px;
    assign n_bytes = c_bytes;
endmodule
