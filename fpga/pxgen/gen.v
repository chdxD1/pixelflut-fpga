// SPDX-License-Identifier: MIT
// =====================================================================================================================
// gen.v - Pixelflut traffic generator at 40G line rate (QSFP TX clock), the frame source in front of tx_mac
//
// Two kinds of traffic towards one Pixelflut server:
//   pixelflut-v6   one 54-byte frame per pixel (tx_mac pads to 60): Ethernet, IPv6 with "no next header", the pixel in
//                  the destination address prefix::xxxx:yyyy:rrgg:bb00. tx_mac needs four clocks for such a frame, so
//                  this runs at ~40 M frames/s, not the 59.5 M of a minimum-gap 40G link.
//   TCP text       N connections; one SYN per connection first (syn toggle), then segments round robin. A segment is
//                  1494 bytes: Ethernet, IPv4, TCP (ACK+PSH, window 0xFFFF) and 72 lines "PX xxxx yyyy rrggbb\n"
//                  (fixed 20 bytes each, leading zeros) = 1440 bytes of payload, ~237 M pixels/s at 40G. Answers are
//                  never looked at (like a raw-socket flooder) and the IP and TCP checksums are 0: the server checks
//                  the Ethernet FCS only.
//
// Pixel order over the region (x0, y0, w, h): rows (x fastest) or columns (y fastest); one pass covers the region
// once. Colour of a pixel in pass e: r = x[7:0] ^ seed[23:16] ^ e, g = y[7:0] ^ seed[15:8], b = {x[10:8], y[10:8], 00}
// ^ seed[7:0], so the host can compute what the canvas must show after a pass. `cont` repeats passes (e advances
// every pass); otherwise the generator stops after one pass.
//
// TCP datapath:
//   group state (x, y binary and BCD) --launch--> L1 (eight coordinates) --> L2 (eight 20-byte lines = 160 bytes)
//   --> group buffer (2) --> serializer (5 words of 32 bytes) --> word FIFO (64) --> framer
// The lines of a group are eight neighbours in the scan order (the region width or height must be a multiple of 8).
// The framer starts a segment only with its 45 payload words in the FIFO, so a frame never stalls inside. Its words:
//   0      header bytes 0..31
//   1      header bytes 32..53, payload bytes 0..9
//   2..45  payload, shifted by 22 bytes: the upper 22 bytes of the previous payload word, 10 bytes of the next
//   46     the last 22 payload bytes
// Byte order everywhere: wire order, the first byte in the low bits (as tx_mac expects).
// =====================================================================================================================
module pxgen_core #(parameter NCONN = 64) (
    input  wire         clk,
    input  wire         link_down,              // level: transceiver reset or receive side not aligned (stops everything)
    // configuration, static while running (register clock domain, used without synchronisers)
    input  wire         run,                    // level, synchronised here
    input  wire         syn_tog,                // toggle: one SYN per connection (only while not running)
    input  wire         clr_tog,                // toggle: clear the counters
    input  wire         mode_tcp,               // 0 pixelflut-v6, 1 TCP text
    input  wire         order_col,              // 0 rows, 1 columns
    input  wire         cont,                   // repeat passes
    input  wire [47:0]  dmac, smac,             // wire order: [47:40] is the first byte
    input  wire [31:0]  sip4, dip4,
    input  wire [15:0]  sport0, dport,          // connection c uses source port sport0 + c
    input  wire [63:0]  pfx,                    // pixelflut-v6: upper 64 bits of the destination address
    input  wire [127:0] sip6,
    input  wire [15:0]  x0, y0, w, h,           // region
    input  wire [15:0]  x0b, y0b,               // x0, y0 as four BCD digits
    input  wire [7:0]   nconn,                  // connections, 1..NCONN
    input  wire [15:0]  gap,                    // idle cycles after every frame (rate limit)
    input  wire [23:0]  seed,
    input  wire [31:0]  isn,                    // initial sequence number of connection c: isn + (c << 24)
    // frame words to tx_mac
    output reg          ov = 1'b0,
    output reg          osop = 1'b0,
    output reg          oeop = 1'b0,
    output reg  [5:0]   olb = 6'd32,
    output reg  [255:0] od = 256'd0,
    input  wire         ordy,
    // status and counters
    output wire [7:0]   epoch_o,                // pass number of the pixels being generated
    output wire         busy,                   // a run is in progress (not stopped after its pass)
    output reg  [31:0]  n_frames = 32'd0,       // frames sent (SYNs included)
    output reg  [31:0]  n_pixels = 32'd0,
    output reg  [31:0]  n_passes = 32'd0,
    output reg  [31:0]  n_stall = 32'd0,        // cycles a word was offered and tx_mac did not take it
    output reg  [31:0]  n_cycles = 32'd0        // cycles while running
);
    // ------------------------------------------------------------------
    // helpers
    // ------------------------------------------------------------------
    function [15:0]  w16;  input [15:0]  v; begin w16 = {v[7:0], v[15:8]}; end endfunction
    function [31:0]  w32;  input [31:0]  v; begin w32 = {v[7:0], v[15:8], v[23:16], v[31:24]}; end endfunction
    function [47:0]  w48;  input [47:0]  v; begin w48 = {v[7:0], v[15:8], v[23:16], v[31:24], v[39:32], v[47:40]}; end endfunction
    function [127:0] w128; input [127:0] v; integer i; begin for (i = 0; i < 16; i = i + 1) w128[8*i +: 8] = v[8*(15-i) +: 8]; end endfunction
    // four BCD digits plus k (0..9), wrapping at 10000
    function [15:0] bcdadd;
        input [15:0] a; input [3:0] k;
        reg [4:0] d; reg c; integer i;
        begin
            c = 1'b0;
            for (i = 0; i < 4; i = i + 1) begin
                d = {1'b0, a[4*i +: 4]} + ((i == 0) ? {1'b0, k} : {4'd0, c});
                c = (d > 5'd9);
                bcdadd[4*i +: 4] = c ? d - 5'd10 : d[3:0];
            end
        end
    endfunction
    function [7:0] dg; input [3:0] v; begin dg = 8'h30 + {4'd0, v}; end endfunction
    function [7:0] hx; input [3:0] v; begin hx = (v < 4'd10) ? 8'h30 + {4'd0, v} : 8'h57 + {4'd0, v}; end endfunction
    function [23:0] colour;
        input [15:0] x, y; input [7:0] e;
        begin colour = {x[7:0] ^ seed[23:16] ^ e, y[7:0] ^ seed[15:8], {x[10:8], y[10:8], 2'b00} ^ seed[7:0]}; end
    endfunction
    // "PX xxxx yyyy rrggbb\n", first character in the low bits
    function [159:0] pxline;
        input [15:0] xb, yb; input [23:0] c;
        begin
            pxline = {8'h0A, hx(c[3:0]), hx(c[7:4]), hx(c[11:8]), hx(c[15:12]), hx(c[19:16]), hx(c[23:20]), 8'h20,
                      dg(yb[3:0]), dg(yb[7:4]), dg(yb[11:8]), dg(yb[15:12]), 8'h20,
                      dg(xb[3:0]), dg(xb[7:4]), dg(xb[11:8]), dg(xb[15:12]), 8'h20, 8'h58, 8'h50};
        end
    endfunction

    // ------------------------------------------------------------------
    // control: run edge, SYN and counter-clear toggles
    // ------------------------------------------------------------------
    reg  [2:0]  s_run = 3'd0, s_syn = 3'd0, s_clr = 3'd0;
    always @(posedge clk) begin
        s_run <= {s_run[1:0], run};
        s_syn <= {s_syn[1:0], syn_tog};
        s_clr <= {s_clr[1:0], clr_tog};
    end
    wire        run_s   = s_run[1] && !link_down;
    wire        start   = s_run[1] && !s_run[2];        // run rising: restart at the region origin
    wire        syn_req = s_syn[1] ^ s_syn[2];
    wire        cclr    = s_clr[1] ^ s_clr[2];
    reg         done = 1'b0;                            // pass finished, not continuous: wait for the next run edge
    reg  [7:0]  epoch = 8'd0;
    assign epoch_o = epoch;
    assign busy = run_s && !done;

    // ------------------------------------------------------------------
    // TCP: group state and launch
    // ------------------------------------------------------------------
    reg  [15:0] gx = 16'd0, gy = 16'd0, gxb = 16'd0, gyb = 16'd0;
    reg  [7:0]  gep = 8'd0;                              // pass of the group state
    reg         gdone = 1'b0;                            // group state ran past the end of a single pass
    reg  [1:0]  infl = 2'd0;                             // groups in L1/L2 plus groups in the buffer: at most 2
    wire [15:0] xend = x0 + w, yend = y0 + h;
    wire        g_last_x = (gx + 16'd8 >= xend), g_last_y = (gy + 16'd8 >= yend);
    wire        gb_pop;                                  // serializer frees a buffer entry (assigned below)
    wire        launch = mode_tcp && busy && !start && !gdone && (infl != 2'd2 || gb_pop);   // not in the start cycle: it clears infl
    reg         l1v = 1'b0, l2v = 1'b0;
    reg  [15:0] l1x [0:7], l1y [0:7], l1xb [0:7], l1yb [0:7];
    reg  [7:0]  l1e = 8'd0;
    reg  [1279:0] l2d = 1280'd0;
    integer k;
    always @(posedge clk) begin
        if (start || !run_s) begin
            gx <= x0; gy <= y0; gxb <= x0b; gyb <= y0b; gep <= epoch; gdone <= 1'b0;
        end else if (launch) begin
            if (!order_col) begin
                if (g_last_x) begin
                    gx <= x0; gxb <= x0b;
                    if (gy + 16'd1 >= yend) begin gy <= y0; gyb <= y0b; gep <= gep + 8'd1; gdone <= !cont; end
                    else begin gy <= gy + 16'd1; gyb <= bcdadd(gyb, 4'd1); end
                end else begin
                    gx <= gx + 16'd8; gxb <= bcdadd(gxb, 4'd8);
                end
            end else begin
                if (g_last_y) begin
                    gy <= y0; gyb <= y0b;
                    if (gx + 16'd1 >= xend) begin gx <= x0; gxb <= x0b; gep <= gep + 8'd1; gdone <= !cont; end
                    else begin gx <= gx + 16'd1; gxb <= bcdadd(gxb, 4'd1); end
                end else begin
                    gy <= gy + 16'd8; gyb <= bcdadd(gyb, 4'd8);
                end
            end
        end
        // L1: the eight coordinates of the group
        l1v <= launch;
        l1e <= gep;
        for (k = 0; k < 8; k = k + 1) begin
            l1x[k]  <= order_col ? gx  : gx + k;
            l1y[k]  <= order_col ? gy + k : gy;
            l1xb[k] <= order_col ? gxb : bcdadd(gxb, k);
            l1yb[k] <= order_col ? bcdadd(gyb, k) : gyb;
        end
        // L2: the eight lines
        l2v <= l1v;
        for (k = 0; k < 8; k = k + 1) l2d[160*k +: 160] <= pxline(l1xb[k], l1yb[k], colour(l1x[k], l1y[k], l1e));
    end

    // ------------------------------------------------------------------
    // TCP: group buffer (2 entries), serializer, word FIFO
    // ------------------------------------------------------------------
    reg  [1279:0] gbuf [0:1];
    reg  [1:0]  gb_v = 2'b00;
    reg         gb_wp = 1'b0, gb_rp = 1'b0;
    reg  [2:0]  sw = 3'd0;                               // word of the current group being serialized
    wire [6:0]  fused;
    wire        fv;
    wire [255:0] fq;
    wire        fpop;
    wire        push = gb_v[gb_rp] && (fused < 7'd62);
    assign gb_pop = push && (sw == 3'd4);
    always @(posedge clk) begin
        if (l2v) begin gbuf[gb_wp] <= l2d; gb_wp <= ~gb_wp; end
        if (push) sw <= (sw == 3'd4) ? 3'd0 : sw + 3'd1;
        if (gb_pop) gb_rp <= ~gb_rp;
        gb_v <= (gb_v | (l2v ? (2'b01 << gb_wp) : 2'b00)) & ~(gb_pop ? (2'b01 << gb_rp) : 2'b00);
        infl <= infl + (launch ? 2'd1 : 2'd0) - (gb_pop ? 2'd1 : 2'd0);
        if (start || !run_s) begin
            gb_v <= 2'b00; gb_wp <= 1'b0; gb_rp <= 1'b0; sw <= 3'd0; infl <= 2'd0;
        end
    end
    wire [1279:0] gcur = gbuf[gb_rp];
    fifo_ft #(.DW(256), .AW(6)) wf (.clk(clk), .clr(start || !run_s), .wr(push), .wd(gcur[256*sw +: 256]), .used(fused),
                                     .v(fv), .q(fq), .pop(fpop));

    // ------------------------------------------------------------------
    // connections: next sequence number per connection
    // ------------------------------------------------------------------
    reg  [31:0] seqr [0:NCONN-1];
    reg  [7:0]  conn = 8'd0;
    reg  [31:0] seq_cur = 32'd0;
    reg  [15:0] ipid = 16'd0;
    initial for (k = 0; k < NCONN; k = k + 1) seqr[k] = 32'd0;

    // ------------------------------------------------------------------
    // pixelflut-v6: pixel state
    // ------------------------------------------------------------------
    reg  [15:0] px = 16'd0, py = 16'd0;
    reg  [7:0]  pep = 8'd0;
    wire [23:0] pc = colour(px, py, pep);

    // ------------------------------------------------------------------
    // frame headers (54 bytes, wire order)
    // ------------------------------------------------------------------
    reg         hsyn = 1'b0;                             // the frame being built is a SYN
    wire [15:0] iplen = hsyn ? 16'd40 : 16'd1480;
    wire [111:0] eth4 = {16'h0008, w48(smac), w48(dmac)};
    wire [159:0] ip4h = {w32(dip4), w32(sip4), 16'h0000, 16'h0640, 16'h0040, w16(ipid), w16(iplen), 16'h0045};
    wire [159:0] tcph = {32'h0000_0000, 16'hFFFF, hsyn ? 16'h0250 : 16'h1850, 32'h0000_0000, w32(seq_cur), w16(dport), w16(sport0 + {8'd0, conn})};
    wire [431:0] hdr4 = {tcph, ip4h, eth4};
    wire [111:0] eth6 = {16'hDD86, w48(smac), w48(dmac)};
    wire [319:0] ip6h = {w128({pfx, px, py, pc, 8'h00}), w128(sip6), 8'h40, 8'h3B, 16'h0000, 32'h0000_0060};
    wire [431:0] hdr6 = {ip6h, eth6};

    // the header of the frame after the current one, for back-to-back frames without a gap
    wire [7:0]   conn_nx;
    wire [31:0]  seq_nx = (conn_nx == conn) ? seq_cur + 32'd1440 : seqr[conn_nx];
    wire [159:0] ip4n = {w32(dip4), w32(sip4), 16'h0000, 16'h0640, 16'h0040, w16(ipid + 16'd1), w16(16'd1480), 16'h0045};
    wire [159:0] tcpn = {32'h0000_0000, 16'hFFFF, 16'h1850, 32'h0000_0000, w32(seq_nx), w16(dport), w16(sport0 + {8'd0, conn_nx})};
    wire [431:0] hdr4n = {tcpn, ip4n, eth4};
    wire [255:0] hdr4n0 = hdr4n[255:0];
    wire         p_last_, p_wrap_;
    wire [15:0]  px_n = order_col ? (p_last_ ? (p_wrap_ ? x0 : px + 16'd1) : px) : (p_last_ ? x0 : px + 16'd1);
    wire [15:0]  py_n = order_col ? (p_last_ ? y0 : py + 16'd1) : (p_last_ ? (p_wrap_ ? y0 : py + 16'd1) : py);
    wire [7:0]   pep_n = (p_last_ && p_wrap_) ? pep + 8'd1 : pep;
    wire [319:0] ip6n = {w128({pfx, px_n, py_n, colour(px_n, py_n, pep_n), 8'h00}), w128(sip6), 8'h40, 8'h3B, 16'h0000, 32'h0000_0060};
    wire [431:0] hdr6n = {ip6n, eth6};
    wire [255:0] hdr6n0 = hdr6n[255:0];

    // ------------------------------------------------------------------
    // framer
    // ------------------------------------------------------------------
    localparam [2:0] IDLE = 3'd0, SYN = 3'd1, SEG = 3'd2, V6 = 3'd3, GAP = 3'd4;
    reg  [2:0]   st = IDLE;
    reg  [5:0]   wn = 6'd0;                              // word of the frame
    reg  [255:0] prev = 256'd0;                          // previous payload word
    reg  [15:0]  gcnt = 16'd0;
    reg  [7:0]   sc = 8'd0;                              // SYN: connection
    wire         take = ov && ordy;
    assign       conn_nx = (conn + 8'd1 >= nconn) ? 8'd0 : conn + 8'd1;
    wire         p_last = order_col ? (py + 16'd1 >= yend) : (px + 16'd1 >= xend);
    wire         p_wrap = order_col ? (px + 16'd1 >= xend) : (py + 16'd1 >= yend);
    assign       p_last_ = p_last;
    assign       p_wrap_ = p_wrap;
    // frame word k (1..45) is computed when word k-1 is taken: low bytes from the FIFO head (payload word k-1), high
    // bytes from `prev` (payload word k-2); the head is popped right then, so 45 pops for 45 payload words
    assign fpop = take && (st == SEG) && (wn <= 6'd44);

    // the word on the output: registered so tx_mac sees a clean register; computed for the word after a take
    reg  [5:0]   nwn;
    reg  [255:0] nod;
    always @(posedge clk) begin
        if (cclr) begin n_frames <= 32'd0; n_pixels <= 32'd0; n_passes <= 32'd0; n_stall <= 32'd0; n_cycles <= 32'd0; end
        else begin
            if (ov && !ordy) n_stall <= n_stall + 32'd1;
            if (busy) n_cycles <= n_cycles + 32'd1;
        end
        if (start) begin
            done <= 1'b0;
            px <= x0; py <= y0; pep <= epoch;
        end
        if (!s_run[1]) done <= 1'b0;
        case (st)
            IDLE: begin
                ov <= 1'b0;
                seq_cur <= seqr[conn];
                if (syn_req && !s_run[1] && !link_down) begin
                    sc <= 8'd0; conn <= 8'd0; st <= SYN; hsyn <= 1'b1;
                    seq_cur <= isn;
                end else if (busy && mode_tcp && fused >= 7'd45 && !start) begin
                    hsyn <= 1'b0; st <= SEG; wn <= 6'd0;
                    ov <= 1'b1; osop <= 1'b1; oeop <= 1'b0; olb <= 6'd32; od <= hdr4[255:0];
                end else if (busy && !mode_tcp && !start) begin
                    st <= V6; wn <= 6'd0;
                    ov <= 1'b1; osop <= 1'b1; oeop <= 1'b0; olb <= 6'd32; od <= hdr6[255:0];
                end
            end
            SYN: begin                                   // two words per SYN, then the next connection
                if (!ov) begin
                    ov <= 1'b1; osop <= 1'b1; oeop <= 1'b0; olb <= 6'd32; od <= hdr4[255:0]; wn <= 6'd0;
                end else if (take) begin
                    if (wn == 6'd0) begin
                        wn <= 6'd1; osop <= 1'b0; oeop <= 1'b1; olb <= 6'd22; od <= {80'd0, hdr4[431:256]};
                    end else begin
                        ov <= 1'b0; n_frames <= n_frames + 32'd1; ipid <= ipid + 16'd1;
                        seqr[sc] <= isn + {sc, 24'd0} + 32'd1;
                        if (sc + 8'd1 >= nconn) begin st <= IDLE; hsyn <= 1'b0; conn <= 8'd0; end
                        else begin sc <= sc + 8'd1; conn <= sc + 8'd1; seq_cur <= isn + {sc + 8'd1, 24'd0}; end
                    end
                end
            end
            SEG: if (take) begin
                wn <= wn + 6'd1;
                osop <= 1'b0;
                if (wn <= 6'd44) prev <= fq;
                case (wn)
                    6'd0:  od <= {fq[79:0], hdr4[431:256]};
                    6'd45: begin od <= {80'd0, prev[255:80]}; oeop <= 1'b1; olb <= 6'd22; end
                    6'd46: begin
                        ov <= 1'b0; oeop <= 1'b0; olb <= 6'd32;
                        n_frames <= n_frames + 32'd1; n_pixels <= n_pixels + 32'd72;
                        seqr[conn] <= seq_cur + 32'd1440; ipid <= ipid + 16'd1; conn <= conn_nx;
                        gcnt <= gap; st <= GAP;
                        if (gap == 16'd0 && busy && fused >= 7'd45) begin       // the next segment follows at once
                            st <= SEG; wn <= 6'd0; seq_cur <= seq_nx;
                            ov <= 1'b1; osop <= 1'b1; od <= hdr4n0;
                        end
                    end
                    default: od <= {fq[79:0], prev[255:80]};
                endcase
            end
            V6: if (take) begin
                if (wn == 6'd0) begin
                    wn <= 6'd1; osop <= 1'b0; oeop <= 1'b1; olb <= 6'd22; od <= {80'd0, hdr6[431:256]};
                end else begin
                    ov <= 1'b0; oeop <= 1'b0; olb <= 6'd32;
                    n_frames <= n_frames + 32'd1; n_pixels <= n_pixels + 32'd1;
                    if (!p_last) begin
                        if (order_col) py <= py + 16'd1; else px <= px + 16'd1;
                    end else begin
                        if (order_col) begin py <= y0; px <= p_wrap ? x0 : px + 16'd1; end
                        else           begin px <= x0; py <= p_wrap ? y0 : py + 16'd1; end
                        if (p_wrap) begin
                            pep <= pep + 8'd1; epoch <= pep + 8'd1; n_passes <= n_passes + 32'd1;
                            if (!cont) done <= 1'b1;
                        end
                    end
                    gcnt <= gap; st <= GAP;
                    if (gap == 16'd0 && busy && !(p_last && p_wrap && !cont)) begin   // the next pixel follows at once
                        st <= V6; wn <= 6'd0;
                        ov <= 1'b1; osop <= 1'b1; od <= hdr6n0;
                    end
                end
            end
            GAP: begin                                   // at least one cycle: seq_cur follows the new connection here
                seq_cur <= seqr[conn];
                if (gcnt == 16'd0) st <= IDLE; else gcnt <= gcnt - 16'd1;
            end
            default: st <= IDLE;
        endcase
        // TCP: a pass is finished when the group state wrapped and every word of it has been sent
        if (mode_tcp && gdone && !done && st == GAP && fused == 7'd0 && infl == 2'd0 && gb_v == 2'b00) begin
            done <= 1'b1;
        end
        if (mode_tcp && launch && ((order_col ? g_last_y && gx + 16'd1 >= xend : g_last_x && gy + 16'd1 >= yend))) begin
            n_passes <= n_passes + 32'd1; epoch <= gep + 8'd1;
        end
        if (link_down) begin st <= IDLE; ov <= 1'b0; end
    end
endmodule
