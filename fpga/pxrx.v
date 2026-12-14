// SPDX-License-Identifier: MIT
// =====================================================================================================================
// pxrx.v - Pixelflut receive classifier (runs in the QSFP RX MAC clock domain, line rate)
//
// Consumes the frame-word ("fw") stream from rx_mac (mac40.v): 256-bit words, byte i of a word in bits [8i+7:8i],
// frame byte 0 (destination MAC) is byte 0 of the sop word. See mac40.v for the full stream contract.
//
// It sniffs the first up to four words (128 bytes) of every frame, classifies, and emits at most one action:
//   - a pixel write      (px_v, px_x/px_y/px_rgb)          pixelflut-v6 (IPv6 dst address) or pingxelflut (ICMPv6 echo)
//   - a reply request    (rq_v, rq_kind + captured fields) ARP reply / neighbour advertisement / pingxelflut size resp
// TCP is handled by a separate engine (tcpeng.v) tapping the same rx_mac output, so pxrx ignores it.
//
// Wire layout (confirmed from the reference DPDK server dpdk-server/pixelflut-v6-server.c):
//   pixelflut-v6  any IPv6 frame, dst addr bytes 8-9 = x (big-endian), 10-11 = y, 12/13/14 = R/G/B, 15 = unused
//   pingxelflut   ICMPv6 echo request, after the 8-byte ICMP header: +0 = 0xCC, +1 x (BE16), +3 y, +5 rgb
// =====================================================================================================================
module pxrx (
    input  wire         clk,                    // rx MAC clock (rxclk q lane 0)
    input  wire         clr,                    // counter clear (toggle)
    // configuration (written slowly from the host, treated as static here)
    input  wire [47:0]  my_mac,                 // our MAC, wire order (my_mac[47:40] = first byte on the wire)
    input  wire [31:0]  my_ip4,                 // our IPv4, wire order (my_ip4[31:24] = first byte)
    input  wire [127:0] my_ip6,                 // our IPv6 /128, wire order (my_ip6[127:120] = first byte)
    input  wire [127:0] px_prefix,              // the pixel prefix, wire order
    input  wire [7:0]   prefix_len,             // its length in bits (default 64)
    input  wire [15:0]  width,                  // canvas width (unused here; px_idx checks the bounds)
    input  wire         resp_en, v6_en, ping_en, prefix_chk,
    input  wire         ndp_pfx,                // answer neighbour solicitations for every address in the pixel prefix (on-link
                                                // mode); off = only for my_ip6 (the prefix is routed to the card)
    // fw input from rx_mac
    input  wire         fv,
    input  wire [255:0] fd,
    input  wire         fsop, feop, ferr,
    input  wire [5:0]   flb,
    // pixel write output (one-cycle pulse)
    output reg          px_v = 1'b0,
    output reg  [15:0]  px_x = 16'd0, px_y = 16'd0,
    output reg  [23:0]  px_rgb = 24'd0,
    // reply request output to pxtx (one-cycle pulse)
    output reg          rq_v = 1'b0,
    output reg  [1:0]   rq_kind = 2'd0,         // 0 = ARP reply, 1 = neighbour advertisement, 2 = ping size response
    output reg  [47:0]  rq_dmac = 48'd0,        // requester / solicitor MAC (reply Ethernet destination)
    output reg  [31:0]  rq_spa = 32'd0,         // ARP: requester IPv4 (the reply's target address); ping: echo id + sequence
    output reg  [127:0] rq_src6 = 128'd0,       // v6: solicitor source address (reply IPv6 destination)
    output reg  [127:0] rq_tgt6 = 128'd0,       // v6: solicited target (NA target / our address for ping)
    // counters
    output wire [31:0]  n_v6, n_ping, n_arp, n_nd, n_rxv6, n_rxother
);
    // ------------------------------------------------------------------
    // header buffer: up to four words (128 bytes) of the current frame
    // ------------------------------------------------------------------
    reg  [1023:0] hb = 1024'd0;                 // words 0..3 stored
    reg  [2:0]    wi = 3'd0;                     // words stored in this frame (saturates at 4)
    reg           decided = 1'b0;                // acted on this frame already
    wire [2:0]    ci = fsop ? 3'd0 : wi;         // index of the word arriving this cycle

    // combinational "view": hb with the arriving word overlaid at its position
    reg  [1023:0] view;
    always @* begin
        view = hb;
        if (fv && ci < 3'd4) view[256*ci +: 256] = fd;
    end

    // stage 1: when the last header word of a frame arrives (4th word or eop), register the header
    wire          trigger = fv && (fsop || !decided) && (feop ? !ferr : ci == 3'd3);   // bad-FCS short frames are ignored
    reg  [1023:0] snap = 1024'd0;
    reg           snap_v = 1'b0;
    always @(posedge clk) begin
        snap_v <= trigger;
        if (trigger) snap <= view;
    end

    // byte / field readers over `snap` (the registered header) (MSB-first = wire order)
    function [7:0]  B;   input [10:0] i; begin B   = snap[8*i +: 8]; end endfunction
    function [15:0] R16; input [10:0] i; begin R16 = {snap[8*i +: 8], snap[8*(i+1) +: 8]}; end endfunction
    function [31:0] R32; input [10:0] i; integer k; begin R32 = 0; for (k=0;k<4;k=k+1) R32 = (R32<<8) | snap[8*(i+k) +: 8]; end endfunction
    function [47:0] R48; input [10:0] i; integer k; begin R48 = 0; for (k=0;k<6;k=k+1) R48 = (R48<<8) | snap[8*(i+k) +: 8]; end endfunction
    function [127:0] R128; input [10:0] i; integer k; begin R128 = 0; for (k=0;k<16;k=k+1) R128 = (R128<<8) | snap[8*(i+k) +: 8]; end endfunction

    // L2 / L3 field extraction (one combinational block: iverilog rejects function calls in net-decl initializers)
    reg          tag1, is_ip6, is_arp, is_icmp6, is_ns, is_na, is_echo, arp_req;
    reg  [10:0]  e, l3;
    reg  [7:0]   nh, ic_type, pk;
    reg  [47:0]  eth_src, arp_sha;
    reg  [31:0]  arp_spa, arp_tpa, pk_idseq;
    reg  [127:0] src6, dst6, ns_tgt;
    reg  [15:0]  pk_x, pk_y, v6_x, v6_y;
    reg  [23:0]  pk_rgb, v6_rgb;
    always @(snap) begin
        tag1  = (B(11'd12) == 8'h81) && (B(11'd13) == 8'h00);            // single 802.1Q tag (0x8100)
        e       = tag1 ? 11'd16 : 11'd12;                               // ethertype offset
        l3      = tag1 ? 11'd18 : 11'd14;                               // L3 header offset
        is_ip6  = (B(e) == 8'h86) && (B(e+11'd1) == 8'hDD) && (B(l3) >> 4 == 8'h6);
        is_arp  = (B(e) == 8'h08) && (B(e+11'd1) == 8'h06);
        eth_src = R48(11'd6);
        nh      = B(l3 + 11'd6);
        src6    = R128(l3 + 11'd8);
        dst6    = R128(l3 + 11'd24);
        is_icmp6= is_ip6 && (nh == 8'd58);
        ic_type = B(l3 + 11'd40);
        is_ns   = is_icmp6 && (ic_type == 8'd135);
        is_na   = is_icmp6 && (ic_type == 8'd136);
        is_echo = is_icmp6 && (ic_type == 8'd128);
        ns_tgt  = R128(l3 + 11'd48);
        pk      = B(l3 + 11'd48);                                          // pingxelflut: after 8-byte ICMP header
        pk_idseq= R32(l3 + 11'd44);                                        // echo identifier + sequence number
        pk_x    = R16(l3 + 11'd49);
        pk_y    = R16(l3 + 11'd51);
        pk_rgb  = {B(l3 + 11'd53), B(l3 + 11'd54), B(l3 + 11'd55)};
        v6_x    = R16(l3 + 11'd32);                                        // pixelflut-v6: dst bytes 8..14
        v6_y    = R16(l3 + 11'd34);
        v6_rgb  = {B(l3 + 11'd36), B(l3 + 11'd37), B(l3 + 11'd38)};
        arp_req = is_arp && (B(l3 + 11'd6) == 8'h00) && (B(l3 + 11'd7) == 8'h01);   // opcode 1
        arp_sha = R48(l3 + 11'd8);
        arp_spa = R32(l3 + 11'd14);
        arp_tpa = R32(l3 + 11'd24);
    end

    // pixel prefix match
    wire [127:0] pfx_mask = (prefix_len >= 8'd128) ? {128{1'b1}} :
                            (prefix_len == 8'd0)   ? 128'd0 : ~({128{1'b1}} >> prefix_len);
    wire         dst_inpfx = (((dst6 ^ px_prefix) & pfx_mask) == 128'd0);
    wire         tgt_inpfx = (((ns_tgt ^ px_prefix) & pfx_mask) == 128'd0);
    wire         dst_is_me = (dst6 == my_ip6);

    // decision conditions (priority: ARP, NS, ping, v6 pixel)
    wire do_arp  = resp_en && is_arp && arp_req && (arp_tpa == my_ip4);
    wire do_na   = resp_en && is_ns && (ns_tgt == my_ip6 || (ndp_pfx && tgt_inpfx)) && (src6 != 128'd0);   // not for duplicate address detection
    wire do_ping = ping_en && is_echo && dst_is_me && (pk == 8'hCC);
    wire do_psz  = resp_en && ping_en && is_echo && dst_is_me && (pk == 8'hAA);
    wire do_v6   = v6_en && is_ip6 && !dst_is_me && !is_ns && !is_na && (prefix_chk ? dst_inpfx : 1'b1);


    // counters
    reg  [31:0] c_v6=0, c_ping=0, c_arp=0, c_nd=0, c_rxv6=0, c_rxoth=0;
    reg  [2:0]  sclr = 0; wire clrp = sclr[2] ^ sclr[1];
    always @(posedge clk) sclr <= {sclr[1:0], clr};

    always @(posedge clk) begin
        px_v <= 1'b0;
        rq_v <= 1'b0;
        // header capture
        if (fv) begin
            if (fsop) begin
                hb[255:0] <= fd;
                wi <= 3'd1;
                decided <= 1'b0;
            end else if (wi < 3'd4) begin
                hb[256*wi +: 256] <= fd;
                wi <= wi + 3'd1;
            end
        end
        if (trigger) decided <= 1'b1;
        // stage 2: classification of the registered header
        if (snap_v) begin
            if (is_ip6)  c_rxv6  <= c_rxv6  + 32'd1;
            else         c_rxoth <= c_rxoth + 32'd1;
            if (do_arp) begin
                rq_v <= 1'b1; rq_kind <= 2'd0; rq_dmac <= arp_sha; rq_spa <= arp_spa;
                c_arp <= c_arp + 32'd1;
            end else if (do_na) begin
                rq_v <= 1'b1; rq_kind <= 2'd1; rq_dmac <= eth_src; rq_src6 <= src6; rq_tgt6 <= ns_tgt;
                c_nd <= c_nd + 32'd1;
            end else if (do_ping) begin
                px_v <= 1'b1; px_x <= pk_x; px_y <= pk_y; px_rgb <= pk_rgb;
                c_ping <= c_ping + 32'd1;
            end else if (do_psz) begin
                rq_v <= 1'b1; rq_kind <= 2'd2; rq_dmac <= eth_src; rq_src6 <= src6; rq_tgt6 <= my_ip6; rq_spa <= pk_idseq;
            end else if (do_v6) begin
                px_v <= 1'b1; px_x <= v6_x; px_y <= v6_y; px_rgb <= v6_rgb;
                c_v6 <= c_v6 + 32'd1;
            end
        end
        if (clrp) begin c_v6<=0; c_ping<=0; c_arp<=0; c_nd<=0; c_rxv6<=0; c_rxoth<=0; end
    end

    assign n_v6 = c_v6; assign n_ping = c_ping; assign n_arp = c_arp;
    assign n_nd = c_nd; assign n_rxv6 = c_rxv6; assign n_rxother = c_rxoth;
endmodule
