// SPDX-License-Identifier: MIT
// =====================================================================================================================
// pxtx.v - reply builder: ARP replies, neighbour advertisements and pingxelflut size responses
//
// Position in the datapath:
//   pxrx (QSFP RX clock) --reply request--> [16-deep dual-clock FIFO] --> pxtx (QSFP TX clock) --fw--> fw_arb -> tx_mac
// A request that finds the FIFO full is dropped (the requester asks again).
//
// Frames built (byte offsets in the frame; tx_mac pads to 60 bytes and appends the FCS):
//   kind 0  ARP reply, 42 bytes
//             0 dst = requester MAC   6 src = my_mac   12 0x0806
//            14 htype 1, ptype 0x0800, hlen 6, plen 4, op 2   22 sha = my_mac   28 spa = my_ip4
//            32 tha = requester MAC   38 tpa = requester IP
//   kind 1  neighbour advertisement, 86 bytes
//             0 dst = solicitor MAC   6 src = my_mac   12 0x86DD
//            14 IPv6: version 6, payload length 32, next header 58, hop limit 255, src = target, dst = solicitor
//            54 ICMPv6: type 136, code 0, checksum, flags S+O (0x60), target, option 2/1 = my_mac
//   kind 2  pingxelflut size response (ICMPv6 echo reply), 67 bytes
//            14 IPv6: payload length 13, next header 58, hop limit 64, src = my address, dst = requester
//            54 ICMPv6: type 129, code 0, checksum, identifier + sequence of the request
//            62 0xBB, width (big-endian 16), height (big-endian 16)
//
// The ICMPv6 checksum is the one's complement sum over the pseudo header and the message, built from partial
// sums in two register stages (C1, C2) and folded in a third (C3) before the frame leaves.
// =====================================================================================================================
module pxtx (
    // request side (QSFP RX clock)
    input  wire         wclk,
    input  wire         rq_v,                   // one-cycle pulse
    input  wire [1:0]   rq_kind,                // 0 ARP reply, 1 neighbour advertisement, 2 ping size response
    input  wire [47:0]  rq_dmac,                // requester MAC
    input  wire [31:0]  rq_spa,                 // ARP: requester IPv4; ping: identifier + sequence
    input  wire [127:0] rq_src6, rq_tgt6,       // v6: requester address, target (NA) / our address (ping)
    // build side (QSFP TX clock)
    input  wire         clk,
    input  wire         arst,                   // FIFO clear (level, e.g. transceiver reset)
    input  wire         clr,                    // counter clear (toggle)
    input  wire [47:0]  my_mac,                 // wire order: [47:40] is the first byte
    input  wire [31:0]  my_ip4,
    input  wire [15:0]  width, height,
    // fw output
    output wire         ov, osop, oeop,
    output wire [5:0]   olb,
    output wire [255:0] od,
    input  wire         ordy,
    output wire [31:0]  n_sent, n_drop          // replies sent (TX clock), requests dropped at the full FIFO (RX clock)
);
    // ------------------------------------------------------------------
    // request FIFO
    // ------------------------------------------------------------------
    wire         wfull, rempty;
    wire [337:0] q;
    reg          pop = 1'b0;
    reg  [31:0]  c_drop = 32'd0, c_sent = 32'd0;
    always @(posedge wclk) if (rq_v && wfull) c_drop <= c_drop + 32'd1;
    dcfifo #(.lpm_width(338), .lpm_numwords(16), .lpm_widthu(4), .lpm_showahead("ON"), .intended_device_family("Arria 10"), .lpm_hint("RAM_BLOCK_TYPE=MLAB"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    f (.data({rq_kind, rq_dmac, rq_spa, rq_src6, rq_tgt6}), .wrreq(rq_v && !wfull), .wrclk(wclk), .rdreq(pop), .rdclk(clk), .q(q),
       .rdempty(rempty), .wrfull(wfull), .aclr(arst), .eccstatus(), .rdfull(), .rdusedw(), .wrempty(), .wrusedw());

    // the request being answered
    reg  [1:0]   kind = 2'd0;
    reg  [47:0]  dmac = 48'd0;
    reg  [31:0]  spa = 32'd0;
    reg  [127:0] src6 = 128'd0, tgt6 = 128'd0;

    // ------------------------------------------------------------------
    // helpers: big-endian value -> wire-order bytes (first byte in the low bits), 16-bit word sums
    // ------------------------------------------------------------------
    function [15:0]  w16;  input [15:0]  v; begin w16 = {v[7:0], v[15:8]}; end endfunction
    function [31:0]  w32;  input [31:0]  v; begin w32 = {v[7:0], v[15:8], v[23:16], v[31:24]}; end endfunction
    function [47:0]  w48;  input [47:0]  v; begin w48 = {v[7:0], v[15:8], v[23:16], v[31:24], v[39:32], v[47:40]}; end endfunction
    function [127:0] w128; input [127:0] v; integer i; begin for (i = 0; i < 16; i = i + 1) w128[8*i +: 8] = v[8*(15-i) +: 8]; end endfunction
    function [19:0]  s128; input [127:0] v; integer i; begin s128 = 20'd0; for (i = 0; i < 8; i = i + 1) s128 = s128 + v[16*i +: 16]; end endfunction

    // ------------------------------------------------------------------
    // checksum pipeline (C1: partial sums, C2: total, C3: fold)
    // ------------------------------------------------------------------
    reg  [23:0]  s_a = 24'd0, s_b = 24'd0, s_c = 24'd0, tot = 24'd0;
    reg  [15:0]  csum = 16'd0;
    wire [16:0]  fold = {1'b0, tot[15:0]} + {9'd0, tot[23:16]};
    // NA constants: payload length 0x0020 + next header 0x003A + type/code 0x8800 + flags 0x6000 + option 0x0201
    wire [23:0]  c_na = 24'h0020 + 24'h003A + 24'h8800 + 24'h6000 + 24'h0201 + my_mac[47:32] + my_mac[31:16] + my_mac[15:0];
    // size response constants: payload length 13 + next header 58 + type/code 0x8100 + id + seq + BB ww / ww hh / hh 00
    wire [23:0]  c_sz = 24'd13 + 24'h003A + 24'h8100 + spa[31:16] + spa[15:0] + {8'hBB, width[15:8]} + {width[7:0], height[15:8]} + {height[7:0], 8'h00};

    // ------------------------------------------------------------------
    // the frame, 96 bytes in wire order
    // ------------------------------------------------------------------
    wire [111:0] eth = {(kind == 2'd0) ? 16'h0608 : 16'hDD86, w48(my_mac), w48(dmac)};
    wire [223:0] arp = {w32(spa), w48(dmac), w32(my_ip4), w48(my_mac), 64'h0200_0406_0008_0100};
    wire [319:0] ip6 = {w128(src6), w128(tgt6), (kind == 2'd1) ? 8'hFF : 8'd64, 8'h3A, (kind == 2'd1) ? 16'h2000 : 16'h0D00, 32'h0000_0060};
    wire [255:0] na  = {w48(my_mac), 16'h0102, w128(tgt6), 32'h0000_0060, w16(csum), 16'h0088};
    wire [103:0] sz  = {w16(height), w16(width), 8'hBB, w32(spa), w16(csum), 16'h0081};
    wire [767:0] frame = (kind == 2'd0) ? {432'd0, arp, eth} :
                         (kind == 2'd1) ? {80'd0, na, ip6, eth} : {232'd0, sz, ip6, eth};
    wire [6:0]   flen = (kind == 2'd0) ? 7'd42 : (kind == 2'd1) ? 7'd86 : 7'd67;

    // ------------------------------------------------------------------
    // sequencer
    // ------------------------------------------------------------------
    localparam [2:0] IDLE = 3'd0, C1 = 3'd1, C2 = 3'd2, C3 = 3'd3, SEND = 3'd4;
    reg  [2:0]  st = IDLE;
    reg  [1:0]  wn = 2'd0;                                  // word being sent
    reg  [2:0]  sclr = 3'd0;
    wire [1:0]  lastw = (flen - 7'd1) >> 5;
    assign ov   = (st == SEND);
    assign osop = (wn == 2'd0);
    assign oeop = (wn == lastw);
    assign olb  = oeop ? (flen - {wn, 5'd0}) : 6'd32;
    assign od   = frame[256*wn +: 256];
    always @(posedge clk) begin
        sclr <= {sclr[1:0], clr};
        pop <= 1'b0;
        case (st)
            IDLE: if (!rempty && !pop) begin
                {kind, dmac, spa, src6, tgt6} <= q;
                pop <= 1'b1;
                st <= C1;
            end
            C1: begin
                s_a <= s128(src6);
                s_b <= s128(tgt6);
                s_c <= (kind == 2'd1) ? c_na + s128(tgt6) : c_sz;      // the NA carries the target twice (source + target field)
                st <= C2;
            end
            C2: begin
                tot <= s_a + s_b + s_c;
                st <= C3;
            end
            C3: begin
                csum <= ~(fold[15:0] + {15'd0, fold[16]});
                wn <= 2'd0;
                st <= SEND;
            end
            SEND: if (ordy) begin
                wn <= wn + 2'd1;
                if (oeop) begin
                    st <= IDLE;
                    c_sent <= c_sent + 32'd1;
                end
            end
            default: st <= IDLE;
        endcase
        if (sclr[2] ^ sclr[1]) c_sent <= 32'd0;
    end
    assign n_sent = c_sent;
    assign n_drop = c_drop;
endmodule
