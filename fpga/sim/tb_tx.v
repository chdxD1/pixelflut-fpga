// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// pxtx: one request of each kind; the frames are checked byte by byte against values built here, the ICMPv6
// checksums by summing pseudo header + message (must give 0xFFFF).
module tb_tx;
    reg wclk = 0, clk = 0;
    always #3.1 wclk = ~wclk;
    always #3 clk = ~clk;
    localparam [47:0]  MYMAC = 48'h02CA7A000002, CLI = 48'hAABBCCDDEE01;
    localparam [31:0]  MYIP4 = {8'd10, 8'd0, 8'd0, 8'd1}, CLIP4 = {8'd10, 8'd0, 8'd0, 8'd9};
    localparam [127:0] TGT = 128'h2001_0db8_0000_0000_0141_0087_1122_3300, SRC = 128'hfe80_0000_0000_0000_a8bb_ccff_fedd_ee01;
    reg          rq_v = 0;
    reg  [1:0]   rq_kind = 0;
    reg  [47:0]  rq_dmac = 0;
    reg  [31:0]  rq_spa = 0;
    reg  [127:0] rq_src6 = 0, rq_tgt6 = 0;
    wire         ov, osop, oeop;
    wire [5:0]   olb;
    wire [255:0] od;
    reg          ordy = 1;
    wire [31:0]  ns, nd;
    pxtx dut (.wclk(wclk), .rq_v(rq_v), .rq_kind(rq_kind), .rq_dmac(rq_dmac), .rq_spa(rq_spa), .rq_src6(rq_src6), .rq_tgt6(rq_tgt6),
              .clk(clk), .arst(1'b0), .clr(1'b0), .my_mac(MYMAC), .my_ip4(MYIP4), .width(16'd1920), .height(16'd1080),
              .ov(ov), .osop(osop), .oeop(oeop), .olb(olb), .od(od), .ordy(ordy), .n_sent(ns), .n_drop(nd));
    always @(posedge clk) ordy <= $random;
    reg  [7:0] fr [0:127];
    integer    flen = 0, got = 0, k, g0, fails = 0;
    always @(posedge clk) if (ov && ordy) begin
        if (osop) flen = 0;
        for (k = 0; k < (oeop ? olb : 32); k = k + 1) begin fr[flen] = od[8*k +: 8]; flen = flen + 1; end
        if (oeop) got = got + 1;
    end
    task req; input [1:0] kd; input [47:0] m; input [31:0] s; input [127:0] a; input [127:0] t; begin
        @(negedge wclk); rq_v = 1; rq_kind = kd; rq_dmac = m; rq_spa = s; rq_src6 = a; rq_tgt6 = t;
        @(negedge wclk); rq_v = 0;
        g0 = got; while (got == g0) @(posedge clk);
        @(posedge clk);
    end endtask
    function [47:0]  g48;  input integer at; g48 = {fr[at], fr[at+1], fr[at+2], fr[at+3], fr[at+4], fr[at+5]}; endfunction
    function [31:0]  g32;  input integer at; g32 = {fr[at], fr[at+1], fr[at+2], fr[at+3]}; endfunction
    function [127:0] g128; input integer at; integer i; begin g128 = 0; for (i = 0; i < 16; i = i + 1) g128 = (g128 << 8) | fr[at+i]; end endfunction
    // one's complement sum over the IPv6 pseudo header and the ICMPv6 message of the frame in fr[]
    function [15:0] icmp6sum; input integer mlen; integer i; reg [31:0] s; begin
        s = mlen + 58;
        for (i = 22; i < 54; i = i + 2) s = s + {fr[i], fr[i+1]};
        for (i = 0; i < mlen; i = i + 2) s = s + {fr[54+i], (i + 1 < mlen) ? fr[54+i+1] : 8'h00};
        s = s[15:0] + s[31:16]; s = s[15:0] + s[31:16];
        icmp6sum = s[15:0];
    end endfunction
    task chk; input ok; input [255:0] what; begin if (!ok) begin fails = fails + 1; $display("FAIL: %0s", what); end end endtask
    initial begin
        repeat (10) @(posedge clk);
        req(2'd0, CLI, CLIP4, 0, 0);
        chk(flen == 42, "arp length");
        chk(g48(0) == CLI && g48(6) == MYMAC && fr[12] == 8'h08 && fr[13] == 8'h06, "arp ethernet");
        chk(g32(14) == 32'h00010800 && g32(18) == 32'h06040002, "arp fixed");
        chk(g48(22) == MYMAC && g32(28) == MYIP4 && g48(32) == CLI && g32(38) == CLIP4, "arp addresses");
        req(2'd1, CLI, 0, SRC, TGT);
        chk(flen == 86, "na length");
        chk(g48(0) == CLI && g48(6) == MYMAC && fr[12] == 8'h86 && fr[13] == 8'hDD, "na ethernet");
        chk(g32(14) == 32'h60000000 && g32(18) == 32'h00203AFF, "na ipv6 fixed");
        chk(g128(22) == TGT && g128(38) == SRC, "na ipv6 addresses");
        chk(fr[54] == 8'd136 && fr[55] == 0 && g32(58) == 32'h60000000 && g128(62) == TGT, "na icmp");
        chk(fr[78] == 2 && fr[79] == 1 && g48(80) == MYMAC, "na option");
        chk(icmp6sum(32) == 16'hFFFF, "na checksum");
        req(2'd2, CLI, 32'h1234_0007, SRC, 128'h2001_0db8_0000_0000_0000_0000_0000_0001);
        chk(flen == 67, "size length");
        chk(g32(18) == 32'h000D3A40 && g128(38) == SRC && g128(22) == 128'h2001_0db8_0000_0000_0000_0000_0000_0001, "size ipv6");
        chk(fr[54] == 8'd129 && g32(58) == 32'h1234_0007 && fr[62] == 8'hBB && {fr[63], fr[64]} == 16'd1920 && {fr[65], fr[66]} == 16'd1080, "size icmp");
        chk(icmp6sum(13) == 16'hFFFF, "size checksum");
        $display("tb_tx: %0d failures, %0d frames", fails, got);
        $finish;
    end
endmodule
