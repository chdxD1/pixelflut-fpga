// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// Directed tests for pxrx: craft Ethernet frames byte-by-byte, push them as the fw stream, check the
// pixel / reply outputs. my_mac 02:ca:7a:00:00:02, my_ip4 10.0.0.1, my_ip6 2001:db8::1 (/64 pixel prefix).
module tb_px;
    reg clk = 0; always #3 clk = ~clk;

    reg         fv=0, fsop=0, feop=0, ferr=0; reg [5:0] flb=32; reg [255:0] fd=0;
    wire        px_v; wire [15:0] px_x, px_y; wire [23:0] px_rgb;
    wire        rq_v; wire [1:0] rq_kind; wire [47:0] rq_dmac; wire [31:0] rq_spa;
    wire [127:0] rq_src6, rq_tgt6;
    wire [31:0] n_v6,n_ping,n_arp,n_nd,n_rxv6,n_rxother;

    localparam [47:0]  MYMAC = 48'h02CA7A000002;
    localparam [31:0]  MYIP4 = {8'd10,8'd0,8'd0,8'd1};
    localparam [127:0] MYIP6 = {16'h2001,16'h0db8,16'h0,16'h0, 16'h0,16'h0,16'h0,16'h1};

    reg ndp_pfx = 1;
    localparam [127:0] PFX = {16'h2001,16'h0db8,16'h0,16'h0, 64'd0};
    pxrx dut (.clk(clk), .clr(1'b0), .my_mac(MYMAC), .my_ip4(MYIP4), .my_ip6(MYIP6), .px_prefix(PFX), .prefix_len(8'd64), .ndp_pfx(ndp_pfx),
              .width(16'd1920), .resp_en(1'b1), .v6_en(1'b1), .ping_en(1'b1), .prefix_chk(1'b1),
              .fv(fv), .fd(fd), .fsop(fsop), .feop(feop), .ferr(ferr), .flb(flb),
              .px_v(px_v), .px_x(px_x), .px_y(px_y), .px_rgb(px_rgb),
              .rq_v(rq_v), .rq_kind(rq_kind), .rq_dmac(rq_dmac), .rq_spa(rq_spa), .rq_src6(rq_src6), .rq_tgt6(rq_tgt6),
              .n_v6(n_v6), .n_ping(n_ping), .n_arp(n_arp), .n_nd(n_nd), .n_rxv6(n_rxv6), .n_rxother(n_rxother));

    // captured outputs
    reg        g_px=0, g_rq=0; reg [15:0] g_x, g_y; reg [23:0] g_rgb;
    reg [1:0]  g_kind; reg [47:0] g_dmac; reg [31:0] g_spa; reg [127:0] g_src6, g_tgt6;
    always @(posedge clk) begin
        if (px_v) begin g_px<=1; g_x<=px_x; g_y<=px_y; g_rgb<=px_rgb; end
        if (rq_v) begin g_rq<=1; g_kind<=rq_kind; g_dmac<=rq_dmac; g_spa<=rq_spa; g_src6<=rq_src6; g_tgt6<=rq_tgt6; end
    end

    integer fails = 0;
    reg [7:0] pb [0:255];
    integer len;

    task clrbuf; integer k; begin for (k=0;k<256;k=k+1) pb[k]=0; len=0; g_px=0; g_rq=0; end endtask
    task put8;   input integer at; input [7:0]  v; begin pb[at]=v; if (at+1>len) len=at+1; end endtask
    task put16;  input integer at; input [15:0] v; begin put8(at,v[15:8]); put8(at+1,v[7:0]); end endtask
    task put32;  input integer at; input [31:0] v; integer k; begin for(k=0;k<4;k=k+1) put8(at+k, v[8*(3-k)+:8]); end endtask
    task put48;  input integer at; input [47:0] v; integer k; begin for(k=0;k<6;k=k+1) put8(at+k, v[8*(5-k)+:8]); end endtask
    task put128; input integer at; input [127:0] v; integer k; begin for(k=0;k<16;k=k+1) put8(at+k, v[8*(15-k)+:8]); end endtask

    task send; integer pos, m; begin
        if (len < 60) len = 60;                 // minimum Ethernet payload (padding)
        pos = 0;
        while (pos < len) begin
            @(negedge clk); fv=1; fsop=(pos==0); feop=(len-pos<=32); flb=feop?(len-pos):32; fd=0;
            for (m=0;m<32;m=m+1) if (pos+m<len) fd[8*m +: 8] = pb[pos+m];
            pos = pos + 32;
        end
        @(negedge clk); fv=0; fsop=0; feop=0;
        repeat (6) @(posedge clk);
    end endtask

    task eth; input [47:0] dst; input [47:0] src; input [15:0] et; begin
        put48(0,dst); put48(6,src); put16(12,et);
    end endtask

    // IPv6 header at offset 14: version/nh/addresses. plen/hoplimit nominal.
    task ip6hdr; input [7:0] nexth; input [127:0] s; input [127:0] d; begin
        put8(14, 8'h60); put8(15,0); put16(16,0);     // version 6, tc/fl 0
        put16(18, 16'd40);                            // payload length (nominal)
        put8(20, nexth); put8(21, 8'd255);            // next header, hop limit
        put128(22, s); put128(38, d);
    end endtask

    localparam [47:0]  CLI  = 48'hAABBCCDDEE01;
    localparam [31:0]  CLIP4= {8'd10,8'd0,8'd0,8'd9};

    initial begin
        clrbuf; repeat (4) @(posedge clk);

        // 1) pixelflut-v6: dst = 2001:db8::(x)(y)(rgb) with x=0x0141 y=0x0087 rgb=0x11 22 33
        clrbuf;
        eth(MYMAC, CLI, 16'h86DD);
        ip6hdr(8'd17 /*UDP, arbitrary*/, {16'h2001,16'h0db8,16'h0,16'h0,16'h0,16'h0,16'h0,16'h0},
               {16'h2001,16'h0db8,16'h0,16'h0, 16'h0141,16'h0087, 16'h1122,16'h3300});
        send;
        if (!g_px || g_x!==16'h0141 || g_y!==16'h0087 || g_rgb!==24'h112233) begin
            $display("FAIL v6 pixel: g_px=%b x=%h y=%h rgb=%h", g_px,g_x,g_y,g_rgb); fails=fails+1;
        end else $display("ok  v6 pixel  x=%h y=%h rgb=%h", g_x,g_y,g_rgb);

        // 2) pingxelflut: ICMPv6 echo to my_ip6, payload 0xCC x=0x0005 y=0x0006 rgb=0xA0B0C0
        clrbuf;
        eth(MYMAC, CLI, 16'h86DD);
        ip6hdr(8'd58, {16'h2001,16'h0db8,16'h0,16'h0,16'h0,16'h0,16'h0,16'h9}, MYIP6);
        put8(54, 8'd128); put8(55,0); put16(56,0); put32(58,0);   // ICMP echo: type128 code0 cksum rest
        put8(62, 8'hCC); put16(63,16'h0005); put16(65,16'h0006); put8(67,8'hA0); put8(68,8'hB0); put8(69,8'hC0);
        send;
        if (!g_px || g_x!==16'h0005 || g_y!==16'h0006 || g_rgb!==24'hA0B0C0) begin
            $display("FAIL ping pixel: g_px=%b x=%h y=%h rgb=%h", g_px,g_x,g_y,g_rgb); fails=fails+1;
        end else $display("ok  ping pixel x=%h y=%h rgb=%h", g_x,g_y,g_rgb);

        // 3) ARP request for my_ip4 from CLI/CLIP4
        clrbuf;
        eth(48'hFFFFFFFFFFFF, CLI, 16'h0806);
        put16(14,16'h0001); put16(16,16'h0800); put8(18,6); put8(19,4); put16(20,16'h0001); // htype/ptype/hlen/plen/op
        put48(22, CLI); put32(28, CLIP4);          // sha, spa
        put48(32, 48'd0); put32(38, MYIP4);        // tha, tpa = my_ip4
        send;
        if (!g_rq || g_kind!==2'd0 || g_dmac!==CLI || g_spa!==CLIP4) begin
            $display("FAIL arp: g_rq=%b kind=%d dmac=%h spa=%h", g_rq,g_kind,g_dmac,g_spa); fails=fails+1;
        end else $display("ok  arp reply req dmac=%h spa=%h", g_dmac,g_spa);

        // 4) Neighbour solicitation for a pixel-prefix target 2001:db8::0141:0087:1122:3300
        clrbuf;
        eth(48'h3333FF000000, CLI, 16'h86DD);
        ip6hdr(8'd58, {16'h2001,16'h0db8,16'h0,16'h0,16'h0,16'h0,16'h0,16'h9},
               128'hFF02_0000_0000_0000_0000_0001_FF22_3300);   // solicited-node multicast dst
        put8(54, 8'd135); put8(55,0); put16(56,0); put32(58,0);  // NS: type135 code0 cksum reserved
        put128(62, {16'h2001,16'h0db8,16'h0,16'h0, 16'h0141,16'h0087, 16'h1122,16'h3300}); // target
        send;
        if (!g_rq || g_kind!==2'd1 || g_dmac!==CLI || g_tgt6!==128'h2001_0db8_0000_0000_0141_0087_1122_3300) begin
            $display("FAIL ns: g_rq=%b kind=%d dmac=%h tgt=%h", g_rq,g_kind,g_dmac,g_tgt6); fails=fails+1;
        end else $display("ok  na reply req dmac=%h tgt=%h", g_dmac,g_tgt6);

        // 5) negative: IPv6 to a different prefix -> nothing
        clrbuf;
        eth(MYMAC, CLI, 16'h86DD);
        ip6hdr(8'd17, {16'h2001,16'h0db8,16'h0,16'h0,16'h0,16'h0,16'h0,16'h0},
               {16'hfd00,16'h0,16'h0,16'h0, 16'h0141,16'h0087, 16'h1122,16'h3300});
        send;
        if (g_px || g_rq) begin $display("FAIL negative: painted/replied on wrong prefix"); fails=fails+1; end
        else $display("ok  negative (wrong prefix ignored)");

        // 6) routed mode: a solicitation for a pixel address stays unanswered, one for my own address is answered
        ndp_pfx = 0;
        clrbuf;
        eth(48'h3333FF000000, CLI, 16'h86DD);
        ip6hdr(8'd58, {16'hfd00,16'h0,16'h0,16'h0,16'h0,16'h0,16'h0,16'h9}, 128'hFF02_0000_0000_0000_0000_0001_FF22_3300);
        put8(54, 8'd135); put8(55,0); put16(56,0); put32(58,0);
        put128(62, {16'h2001,16'h0db8,16'h0,16'h0, 16'h0141,16'h0087, 16'h1122,16'h3300});
        send;
        if (g_rq) begin $display("FAIL routed mode: answered NDP for a pixel address"); fails=fails+1; end
        else $display("ok  routed mode: no NA for a pixel address");
        clrbuf;
        eth(48'h3333FF000001, CLI, 16'h86DD);
        ip6hdr(8'd58, {16'hfd00,16'h0,16'h0,16'h0,16'h0,16'h0,16'h0,16'h9}, 128'hFF02_0000_0000_0000_0000_0001_FF00_0001);
        put8(54, 8'd135); put8(55,0); put16(56,0); put32(58,0);
        put128(62, MYIP6);
        send;
        if (!g_rq || g_kind!==2'd1 || g_tgt6!==MYIP6) begin $display("FAIL routed mode: no NA for my address"); fails=fails+1; end
        else $display("ok  routed mode: NA for my own address");
        $display("tb_px: %0d failures (v6=%0d ping=%0d arp=%0d nd=%0d rxv6=%0d other=%0d)",
                 fails, n_v6, n_ping, n_arp, n_nd, n_rxv6, n_rxother);
        $finish;
    end
endmodule
