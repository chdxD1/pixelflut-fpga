// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// fbwr: pixels from two sources (different clocks) -> Avalon bursts into a host memory model, compared with a
// reference framebuffer. Chunk bases are deliberately non-contiguous; waitrequest is random.
module tb_fbwr;
    reg ca = 0, cb = 0, cp = 0;
    always #3.1 ca = ~ca;
    always #3.3 cb = ~cb;
    always #4 cp = ~cp;
    reg         av = 0, bv = 0;
    reg  [15:0] ax = 0, ay = 0, bx = 0, by = 0;
    reg  [23:0] ac = 0, bc = 0;
    wire        aqv, bqv, apop, bpop;
    wire [20:0] aqi, bqi;
    wire [23:0] aqc, bqc;
    wire [31:0] adrop, aoob, bdrop, boob, nb, np, dbg;
    px_in pa (.clk(ca), .clr(1'b0), .en(1'b1), .width(16'd1920), .height(16'd1080), .px_v(av), .px_x(ax), .px_y(ay), .px_rgb(ac),
              .rclk(cp), .arst(1'b0), .q_v(aqv), .q_idx(aqi), .q_rgb(aqc), .q_pop(apop), .n_drop(adrop), .n_oob(aoob));
    px_in pb (.clk(cb), .clr(1'b0), .en(1'b1), .width(16'd1920), .height(16'd1080), .px_v(bv), .px_x(bx), .px_y(by), .px_rgb(bc),
              .rclk(cp), .arst(1'b0), .q_v(bqv), .q_idx(bqi), .q_rgb(bqc), .q_pop(bpop), .n_drop(bdrop), .n_oob(boob));
    reg  [31:0] tlo = 0, thi = 0;
    reg  [4:0]  tset = 0;
    wire [63:0] ma;
    wire [2:0]  mbc;
    wire [127:0] md;
    wire [15:0] mbe;
    wire        mw;
    reg         mwait = 0;
    fbwr dut (.clk(cp), .clr(1'b0), .a_v(aqv), .b_v(bqv), .a_idx(aqi), .b_idx(bqi), .a_rgb(aqc), .b_rgb(bqc), .a_pop(apop), .b_pop(bpop),
              .tbl_lo(tlo), .tbl_hi(thi), .tbl_set(tset), .m_address(ma), .m_burstcount(mbc), .m_writedata(md), .m_byteenable(mbe),
              .m_write(mw), .m_waitrequest(mwait), .n_bursts(nb), .n_pixels(np), .dbg(dbg));

    // host memory model: chunk i at 0x1_0000_0000 + i * 0x300000
    reg  [7:0]  mem [0:8388607];
    reg  [31:0] expw [0:2097151];
    reg         touched [0:2097151];
    integer     i, fails = 0, beats = 0, bursts = 0, left = 0, k;
    reg  [63:0] addr;
    reg  [63:0] rel;
    integer     chunk;
    reg         be_seen, be_gap, be_bad;
    always @(posedge cp) mwait <= ($random & 3) == 0;
    always @(posedge cp) if (mw && !mwait) begin
        if (left == 0) begin
            addr = ma;
            left = mbc;
            bursts = bursts + 1;
        end
        rel = addr - 64'h1_0000_0000;
        chunk = rel / 64'h300000;
        if (chunk > 7 || (rel % 64'h300000) >= 64'h100000) begin
            fails = fails + 1;
            $display("FAIL: write outside the chunks, addr %h", addr);
        end
        // byte enables must be contiguous
        be_seen = 0; be_gap = 0; be_bad = 0;
        for (k = 0; k < 16; k = k + 1) begin
            if (mbe[k]) begin
                if (be_gap) be_bad = 1;
                be_seen = 1;
                mem[chunk * 1048576 + (rel % 64'h300000) + k] = md[8*k +: 8];
            end
            else if (be_seen) be_gap = 1;
        end
        if (be_bad || !be_seen) begin
            fails = fails + 1;
            $display("FAIL: byte enables %b", mbe);
        end
        if (addr[5:0] + 16 > 64 && left > 1) begin
            fails = fails + 1;
            $display("FAIL: burst crosses a 64-byte line");
        end
        addr = addr + 16;
        left = left - 1;
        beats = beats + 1;
    end

    integer n, k2, rx, ry, gap = 0;
    task pxa; input [15:0] x; input [15:0] y; input [23:0] c; begin
        @(negedge ca); av = 1; ax = x; ay = y; ac = c;
        if (x < 1920 && y < 1080) begin expw[x + y * 1920] = {8'h00, c}; touched[x + y * 1920] = 1; end
        @(negedge ca); av = 0; repeat (gap) @(negedge ca);
    end endtask
    task pxb; input [15:0] x; input [15:0] y; input [23:0] c; begin
        @(negedge cb); bv = 1; bx = x; by = y; bc = c;
        if (x < 1920 && y < 1080) begin expw[x + y * 1920] = {8'h00, c}; touched[x + y * 1920] = 1; end
        @(negedge cb); bv = 0; repeat (gap) @(negedge cb);
    end endtask
    initial begin
        for (i = 0; i < 2097152; i = i + 1) touched[i] = 0;
        for (i = 0; i < 8; i = i + 1) begin
            @(negedge cp); tlo = i * 32'h300000; thi = 32'd1; tset = {~tset[4], 1'b0, i[2:0]};
            repeat (6) @(posedge cp);
        end
        // a row in order (write combining), first and last pixel of the canvas, out of bounds, an overwritten pixel
        for (n = 0; n < 200; n = n + 1) pxa(100 + n, 7, 24'h102030 + n);
        pxa(0, 0, 24'hAABBCC);
        pxa(1919, 1079, 24'h010203);
        pxa(1920, 5, 24'hFFFFFF);
        pxa(5, 1080, 24'hFFFFFF);
        pxa(50, 50, 24'h111111);
        pxa(50, 50, 24'h222222);
        // source B on its own rows so the final value of every pixel is defined
        gap = 10;
        fork
            for (n = 0; n < 3000; n = n + 1) begin rx = $random; ry = $random; pxa(rx[10:0] % 1920, (ry[9:0] % 540) * 2, $random); end
            for (k2 = 0; k2 < 3000; k2 = k2 + 1) pxb((k2 * 7) % 1920, ((k2 * 13) % 540) * 2 + 1, k2);
        join
        repeat (2000) @(posedge cp);
        for (i = 0; i < 2097152; i = i + 1) if (touched[i]) begin
            chunk = i / 262144;
            if ({mem[4*i+3], mem[4*i+2], mem[4*i+1], mem[4*i]} !== expw[i]) begin
                if (fails < 10) $display("FAIL: word %0d = %h, expected %h", i, {mem[4*i+3], mem[4*i+2], mem[4*i+1], mem[4*i]}, expw[i]);
                fails = fails + 1;
            end
        end
        if (aoob != 2) begin fails = fails + 1; $display("FAIL: oob count %0d", aoob); end
        $display("tb_fbwr: %0d failures, %0d pixels in %0d bursts / %0d beats, drops %0d/%0d", fails, np, bursts, beats, adrop, bdrop);
        $finish;
    end
endmodule
