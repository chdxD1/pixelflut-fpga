// SPDX-License-Identifier: MIT
// =====================================================================================================================
// tcpeng.v - minimal TCP server for the classic ASCII Pixelflut protocol (QSFP TX clock)
//
// Position in the datapath:
//   rx_mac --(frames to my_mac with IP protocol TCP)--> fw_fifo --> tcpeng --px--> px_in B (fbwr.v)
//                                                                     \--fw--> fw_fifo (store and forward) -> fw_arb -> tx_mac
//
// Scope: NCONN connections, IPv4 and IPv6, in-order data only. A segment whose sequence number is not the next
// expected one is answered with a duplicate ACK and dropped (the sender retransmits). Our own data (responses) is
// sent once and never retransmitted; the receive window is always WIN (everything accepted is consumed at once),
// chosen so that all connections together cannot overrun the frame FIFO in front of the engine.
// This is a server for cooperative clients on a local link, not a line-rate TCP offload: the payload is parsed one
// byte per clock (about 160 MB/s).
//
// Commands (one per line, "\n" terminated, "\r" ignored):
//   PX <x> <y> <rrggbb>     set a pixel          PX <x> <y> <rrggbbaa>   the same, skipped when aa = 00
//   PX <x> <y> <gg>         set a grey pixel     PX <x> <y>              -> "PX <x> <y> <rrggbb>" read from the canvas
//   SIZE                    -> "SIZE <w> <h>"                               (no answer outside the canvas)
//   HELP                    -> a short text
// A segment's responses are collected in a 256-byte buffer and sent with its ACK; responses beyond that are dropped.
//
// Segment processing (one segment at a time; the input FIFO holds whole frames):
//   HDR     collect the first three words (96 bytes: all fixed header fields of both IP versions)
//   PARSE   register the fields           LOOK    compare with the connection slots
//   DECIDE  SYN: (re)open a slot, answer SYN+ACK | RST: close | in order: parse payload, ACK (+FIN: FIN+ACK, close)
//           | out of order: duplicate ACK | unknown connection with data: RST
//   PAY     walk the payload bytes through the command parser (response text generation stalls the walk)
//   DRAIN   pop the rest of the frame     COMMIT  on a good FCS write the slot back and start the reply
//   R1..R3  checksums                     EMIT    header + response buffer, byte by byte into 32-byte words
// Nothing is committed for a frame with a bad FCS (pixels it painted stay painted).
//
// Slot state (registers): valid, v6, remote address / port, rcv_nxt, snd_nxt, and the command parser's state (a command
// can span segments).
// =====================================================================================================================
module tcpeng #(
    parameter NCONN = 8,                        // connection slots
    parameter [15:0] WIN = 16'd8192             // advertised receive window: NCONN * WIN must fit the input FIFO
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
    // pixels to px_in
    output reg          px_v = 1'b0,
    output reg  [15:0]  px_x = 16'd0, px_y = 16'd0,
    output reg  [23:0]  px_rgb = 24'd0,
    // canvas read-back: a request, answered within a few clocks (never, for a position outside the canvas)
    output reg          rd_req = 1'b0,
    output reg  [15:0]  rd_x = 16'd0, rd_y = 16'd0,
    input  wire         rd_v,
    input  wire [23:0]  rd_rgb,
    output wire [31:0]  n_syn, n_px, n_bytes    // connections opened, pixels set, payload bytes parsed
);
    localparam LW = $clog2(NCONN);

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

    // ------------------------------------------------------------------
    // connection slots
    // ------------------------------------------------------------------
    reg              s_valid [0:NCONN-1];
    reg              s_v6    [0:NCONN-1];
    reg  [127:0]     s_rip   [0:NCONN-1];
    reg  [15:0]      s_rport [0:NCONN-1];
    reg  [31:0]      s_rcv   [0:NCONN-1];
    reg  [31:0]      s_snd   [0:NCONN-1];
    reg  [3:0]       s_pst   [0:NCONN-1];        // command parser state
    reg  [15:0]      s_pxx   [0:NCONN-1];
    reg  [15:0]      s_pyy   [0:NCONN-1];
    reg  [31:0]      s_pc    [0:NCONN-1];
    reg  [3:0]       s_pn    [0:NCONN-1];
    integer          si;
    initial for (si = 0; si < NCONN; si = si + 1) begin
        s_valid[si] = 1'b0; s_v6[si] = 1'b0; s_rip[si] = 128'd0; s_rport[si] = 16'd0;
        s_rcv[si] = 32'd0; s_snd[si] = 32'd0; s_pst[si] = 4'd0; s_pxx[si] = 16'd0; s_pyy[si] = 16'd0; s_pc[si] = 32'd0; s_pn[si] = 4'd0;
    end

    // ------------------------------------------------------------------
    // state
    // ------------------------------------------------------------------
    localparam [3:0] S_HDR = 4'd0, S_PARSE = 4'd1, S_LOOK = 4'd2, S_DECIDE = 4'd3, S_PAY = 4'd4, S_DRAIN = 4'd5, S_COMMIT = 4'd6,
                     S_R1 = 4'd7, S_R2 = 4'd8, S_R3 = 4'd9, S_EMIT = 4'd10;
    reg  [3:0]   st = S_HDR;
    // the frame
    reg  [767:0] hw = 768'd0;                    // header words 0..2
    reg  [1:0]   hcnt = 2'd0;                    // header words stored
    reg  [255:0] cw = 256'd0;                    // the payload word being walked (frame bytes >= 96)
    reg  [11:0]  favail = 12'd0;                 // frame bytes received so far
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
    reg          hit = 1'b0, anyfree = 1'b0;
    reg  [LW-1:0] hidx = 0, fidx = 0, rr = 0;
    // working copy of the connection for this segment
    reg  [LW-1:0] slot = 0;
    reg          w_wr = 1'b0, w_valid = 1'b0;    // write the slot at commit / its valid bit then
    reg  [31:0]  w_rcv = 32'd0, w_snd = 32'd0;
    reg  [3:0]   pst = 4'd0, pn = 4'd0;
    reg  [15:0]  pxx = 16'd0, pyy = 16'd0;
    reg  [31:0]  pc = 32'd0;
    reg          inorder = 1'b0;                 // the payload is being parsed
    // reply
    localparam [2:0] K_NONE = 3'd0, K_SYNACK = 3'd1, K_ACK = 3'd2, K_FINACK = 3'd3, K_RST = 3'd4;
    reg  [2:0]   rk = K_NONE;
    reg  [31:0]  r_seq = 32'd0, r_ack = 32'd0;
    reg  [31:0]  iss = 32'h1000_0000;            // initial send sequence numbers: a free-running counter
    // payload walk
    reg  [11:0]  idx = 12'd0;                    // frame offset of the next payload byte
    reg  [15:0]  remain = 16'd0;
    // response buffer and text generator
    reg  [7:0]   rb [0:255];
    reg  [8:0]   rlen = 9'd0;
    reg  [23:0]  psum = 24'd0;                   // one's complement sum of the response bytes
    localparam [2:0] E_IDLE = 3'd0, E_CHAR = 3'd1, E_BCD = 3'd2, E_DIG = 3'd3, E_RDW = 3'd4, E_HEX = 3'd5;
    reg  [2:0]   es = E_IDLE;
    reg  [23:0]  eC = 24'd0;                     // colour read back
    reg  [5:0]   ewait = 6'd0;                   // read-back timeout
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
    wire [191:0] h_tcp = {w16(r_mss), 16'h0402, 16'h0000, w16(ckT), w16(WIN), 2'b00, r_flags, r_syn ? 8'h60 : 8'h50,
                          w32(r_ack), w32(r_seq), w16(rport), w16(port)};
    wire [623:0] hdr = r6 ? {h_tcp, h_ip6, h_eth} : {160'd0, h_tcp, h_ip4, h_eth};
    wire [6:0]   hlen = 7'd14 + (r6 ? 7'd40 : 7'd20) + (r_syn ? 7'd24 : 7'd20);
    reg  [9:0]   ei = 10'd0;                     // byte being emitted
    wire [9:0]   etot = {3'd0, hlen} + {1'b0, rlen};
    wire [7:0]   ebyte = (ei < {3'd0, hlen}) ? hdr[8*ei[6:0] +: 8] : rb[ei - {3'd0, hlen}];

    // ------------------------------------------------------------------
    // payload byte and command parser decode
    // ------------------------------------------------------------------
    localparam [3:0] L_START = 4'd0, L_P = 4'd1, L_PX = 4'd2, L_X = 4'd3, L_Y = 4'd4, L_C = 4'd5, L_S1 = 4'd6, L_S2 = 4'd7, L_S3 = 4'd8,
                     L_SE = 4'd9, L_H1 = 4'd10, L_H2 = 4'd11, L_H3 = 4'd12, L_HE = 4'd13, L_SKIP = 4'd14;
    wire [7:0]   c = (idx < 12'd96) ? hw[8*idx[6:0] +: 8] : cw[8*idx[4:0] +: 8];
    wire         c_dig = (c >= "0") && (c <= "9");
    wire         c_hex = c_dig || (c >= "a" && c <= "f") || (c >= "A" && c <= "F");
    wire [3:0]   c_val = c_dig ? c[3:0] : c[3:0] + 4'd9;
    wire         have = (idx < favail);
    wire         need_pop = (st == S_PAY) && (es == E_IDLE) && (remain != 16'd0) && !have && !f_eop;
    assign       irdy = (st == S_HDR) || need_pop || (st == S_DRAIN && !f_eop);
    wire [11:0]  ibytes = ieop ? {6'd0, ilb} : 12'd32;

    wire [3:0]   bcd4 = bcd[19:16];
    // double dabble step: add 3 to every digit >= 5, then shift in the next bit
    function [19:0] dabble; input [19:0] b; input in; integer k; reg [19:0] t; begin
        t = b;
        for (k = 0; k < 5; k = k + 1) if (t[4*k +: 4] >= 4'd5) t[4*k +: 4] = t[4*k +: 4] + 4'd3;
        dabble = {t[18:0], in};
    end endfunction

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
        case (st)
            // ---- collect the header words ----
            S_HDR: if (iv) begin
                if (isop) begin
                    hw <= {512'd0, id};
                    hcnt <= 2'd1;
                    favail <= ibytes;
                end
                else begin
                    hw[256*hcnt +: 256] <= id;
                    hcnt <= hcnt + 2'd1;
                    favail <= favail + ibytes;
                end
                f_eop <= ieop;
                f_err <= ierr;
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
            // ---- compare with the slots (lowest matching / lowest free index) ----
            S_LOOK: begin
                hit <= 1'b0;
                anyfree <= 1'b0;
                for (li = NCONN - 1; li >= 0; li = li - 1) begin
                    if (s_valid[li] && s_v6[li] == is6 && s_rport[li] == rport && s_rip[li] == rip) begin
                        hit <= 1'b1;
                        hidx <= li;
                    end
                    if (!s_valid[li]) begin
                        anyfree <= 1'b1;
                        fidx <= li;
                    end
                end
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
                idx <= poff;
                remain <= plen;
                slot <= hidx;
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
                    // open (or reopen) a connection: a free slot, else the round-robin victim
                    slot <= hit ? hidx : anyfree ? fidx : rr;
                    if (!hit && !anyfree) rr <= rr + 1'b1;
                    w_wr <= 1'b1;
                    w_rcv <= seq + 32'd1;
                    w_snd <= iss + 32'd1;
                    pst <= L_START;
                    rk <= K_SYNACK;
                    r_seq <= iss;
                    r_ack <= seq + 32'd1;
                    c_syn <= c_syn + 32'd1;
                end
                else if (hit) begin
                    w_rcv <= s_rcv[hidx];
                    w_snd <= s_snd[hidx];
                    r_seq <= s_snd[hidx];
                    r_ack <= s_rcv[hidx];
                    pst <= s_pst[hidx];
                    pxx <= s_pxx[hidx];
                    pyy <= s_pyy[hidx];
                    pc  <= s_pc[hidx];
                    pn  <= s_pn[hidx];
                    if (seq == s_rcv[hidx]) begin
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
                            ewait <= ewait + 6'd1;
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
                else if (remain == 16'd0) st <= S_DRAIN;
                else if (have) begin
                    idx <= idx + 12'd1;
                    remain <= remain - 16'd1;
                    c_bytes <= c_bytes + 32'd1;
                    if (c == "\n") begin
                        pst <= L_START;
                        case (pst)
                            L_Y: if (pn != 4'd0) begin                  // read a pixel: ask the canvas, then answer
                                rd_req <= 1'b1;
                                rd_x <= pxx;
                                rd_y <= pyy;
                                eA <= pxx;
                                eB <= pyy;
                                ewait <= 6'd0;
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
                else if (f_eop) begin
                    f_err <= 1'b1;                                      // frame shorter than its IP length: do not commit
                    st <= S_DRAIN;
                end
                else if (iv) begin
                    cw <= id;
                    favail <= favail + ibytes;
                    f_eop <= ieop;
                    f_err <= ierr;
                end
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
                if (!f_err) begin
                    if (inorder) begin
                        // in-order segment: everything was consumed
                        r_ack <= w_rcv + {16'd0, plen} + {31'd0, f_fin};
                        rk <= f_fin ? K_FINACK : K_ACK;
                    end
                    if (w_wr) begin
                        s_valid[slot] <= w_valid && !(inorder && f_fin);
                        s_v6[slot]    <= is6;
                        s_rip[slot]   <= rip;
                        s_rport[slot] <= rport;
                        s_rcv[slot]   <= inorder ? w_rcv + {16'd0, plen} + {31'd0, f_fin} : w_rcv;
                        s_snd[slot]   <= inorder ? w_snd + {23'd0, rlen} : w_snd;
                        s_pst[slot]   <= pst;
                        s_pxx[slot]   <= pxx;
                        s_pyy[slot]   <= pyy;
                        s_pc[slot]    <= pc;
                        s_pn[slot]    <= pn;
                    end
                    if (inorder || rk != K_NONE) st <= S_R1;
                end
            end
            S_R1: begin
                sL <= r6 ? s128(my_ip6) : {8'd0, my_ip4[31:16]} + {8'd0, my_ip4[15:0]};
                sR <= r6 ? s128(rip) : {8'd0, rip[31:16]} + {8'd0, rip[15:0]};
                sT <= {8'd0, port} + {8'd0, rport} + {8'd0, r_seq[31:16]} + {8'd0, r_seq[15:0]} + {8'd0, r_ack[31:16]} + {8'd0, r_ack[15:0]}
                      + {8'd0, r_syn ? 8'h60 : 8'h50, 2'b00, r_flags} + {8'd0, WIN} + 24'd6 + {8'd0, r_tlen}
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
            // ---- reply frame, one byte per cycle ----
            S_EMIT: begin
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
