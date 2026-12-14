// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// canvas: pixels from source A (bursts up to one per clock) and source B (FIFO) go into the block RAM canvas; the
// scan-out's PCIe bursts land in a host memory model with scattered chunks. After two more complete passes the
// canvas (2073600 words of the framebuffer) must equal the reference (last write wins, positions beyond the canvas
// are ignored); read-backs return the stored colours; then the canvas is cleared and must read all black.
module tb_canvas;
    reg wclk = 0, sclk = 0, clk = 0;
    always #3.1 wclk = ~wclk;
    always #3.103 sclk = ~sclk;
    always #2 clk = ~clk;
    reg          a_v = 0, b_v = 0, clear = 0;
    reg  [20:0]  a_idx = 0, b_idx = 0;
    reg  [23:0]  a_rgb = 0, b_rgb = 0;
    wire         b_pop, rb_v;
    reg          rb_req = 0;
    reg  [20:0]  rb_idx = 0;
    wire [23:0]  rb_rgb;
    reg  [31:0]  tlo = 0, thi = 0;
    reg  [4:0]   tset = 0;
    wire [63:0]  ma;
    wire [5:0]   mbc;
    wire [127:0] md;
    wire [15:0]  mbe;
    wire         mw;
    reg          mwait = 0;
    wire [31:0]  np, nb, nf;
    canvas dut (.wclk(wclk), .pclr(1'b0), .clear(clear), .a_v(a_v), .a_idx(a_idx), .a_rgb(a_rgb), .b_v(b_v), .b_idx(b_idx), .b_rgb(b_rgb), .b_pop(b_pop),
                .sclk(sclk), .arst(1'b0), .rb_req(rb_req), .rb_idx(rb_idx), .rb_v(rb_v), .rb_rgb(rb_rgb), .clk(clk), .on(1'b1), .tbl_lo(tlo), .tbl_hi(thi), .tbl_set(tset),
                .m_address(ma), .m_burstcount(mbc), .m_writedata(md), .m_byteenable(mbe), .m_write(mw), .m_waitrequest(mwait),
                .n_pixels(np), .n_bursts(nb), .n_frames(nf));
    reg  [31:0] mem [0:2097151];
    reg  [31:0] expw [0:2097151];
    integer     fails = 0, left = 0, i, k, n, chunk, target;
    reg  [63:0] addr, rel;
    always @(posedge clk) mwait <= ($random & 7) == 0;
    always @(posedge clk) if (mw && !mwait) begin
        if (left == 0) begin
            addr = ma;
            left = mbc;
            if (mbc != 16 || ma[7:0] != 0) begin fails = fails + 1; $display("FAIL: burst of %0d at %h", mbc, ma); end
        end
        rel = addr - 64'h1_0000_0000;
        chunk = rel / 64'h300000;
        if (chunk > 7 || (rel % 64'h300000) >= 64'h100000 || mbe != 16'hFFFF) begin fails = fails + 1; $display("FAIL: write at %h be %h", addr, mbe); end
        for (k = 0; k < 4; k = k + 1) mem[chunk * 262144 + (rel % 64'h300000) / 4 + k] = md[32*k +: 32];
        addr = addr + 16;
        left = left - 1;
    end
    localparam NPIX = 2073600;
    function [31:0] shade; input [23:0] c; begin shade = {8'h00, c}; end endfunction
    task rdback; input [20:0] idx; begin
        @(negedge sclk); rb_req = 1; rb_idx = idx;
        @(negedge sclk); rb_req = 0;
        while (!rb_v) @(posedge sclk);
        if (rb_rgb !== expw[idx][23:0]) begin fails = fails + 1; $display("FAIL read-back %0d: %h, expected %h", idx, rb_rgb, expw[idx][23:0]); end
        @(posedge sclk);
    end endtask
    task check; input [255:0] what; begin
        target = nf + 2;                        // one complete pass that started after this moment
        while (nf < target) @(posedge clk);
        n = 0;
        for (i = 0; i < NPIX; i = i + 1) if (mem[i] !== expw[i]) begin
            if (n < 5) $display("FAIL %0s: word %0d = %h, expected %h", what, i, mem[i], expw[i]);
            n = n + 1;
        end
        if (n) fails = fails + 1;
        $display("%0s: %0d wrong words, %0d passes, %0d bursts", what, n, nf, nb);
    end endtask
    reg [31:0] r1, r2;
    initial begin
        for (i = 0; i < 2097152; i = i + 1) begin expw[i] = 0; mem[i] = 0; end
        for (i = 0; i < 8; i = i + 1) begin
            @(negedge clk); tlo = i * 32'h300000; thi = 32'd1; tset = {~tset[4], 1'b0, i[2:0]};
            repeat (6) @(posedge clk);
        end
        // source A: 20000 pixels back to back (one per clock), scattered, some positions twice
        for (n = 0; n < 20000; n = n + 1) begin
            @(negedge wclk); r1 = $random; r2 = $random;
            a_v = 1; a_idx = (n % 7 == 0) ? 21'd12345 : r1[20:0]; a_rgb = r2[23:0];
            if (a_idx < NPIX) expw[a_idx] = shade(a_rgb);
        end
        @(negedge wclk); a_v = 0;
        // source B: 5000 pixels through the FIFO handshake while A sends every other clock
        for (n = 0; n < 5000; n = n + 1) begin
            r1 = $random; r2 = $random;
            b_v = 1; b_idx = 21'd1048576 + r1[19:0] % 1000000; b_rgb = r2[23:0];
            @(negedge wclk);
            a_v = n[0]; a_idx = {1'b0, r2[19:0]}; a_rgb = r1[23:0];
            if (a_v) expw[a_idx] = shade(a_rgb);
            @(posedge wclk);
            while (!b_pop) begin
                @(negedge wclk); a_v = 0;
                @(posedge wclk);
            end
            expw[b_idx] = shade(b_rgb);
        end
        @(negedge wclk); a_v = 0; b_v = 0;
        // first and last word of the framebuffer
        @(negedge wclk); a_v = 1; a_idx = 21'd0; a_rgb = 24'hFFFFFF; expw[0] = shade(24'hFFFFFF);
        @(negedge wclk); a_idx = NPIX - 1; a_rgb = 24'h123456; expw[NPIX - 1] = shade(24'h123456);
        @(negedge wclk); a_idx = NPIX; a_rgb = 24'hEEEEEE;      // just beyond the canvas: ignored
        @(negedge wclk); a_v = 0;
        check("after writes");
        rdback(21'd0); rdback(NPIX - 1); rdback(21'd12345); rdback(21'd12346); rdback(21'd7); rdback(21'd1048579);
        for (n = 0; n < 200; n = n + 1) begin r1 = $random; rdback(r1[20:0] % NPIX); end
        clear = 1;
        for (i = 0; i < 2097152; i = i + 1) expw[i] = 0;
        check("after clear");
        $display("tb_canvas: %0d failures, %0d pixels written", fails, np);
        $finish;
    end
endmodule
