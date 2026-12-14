// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// canvas_log: pixels from the two show-ahead sources go through the region logs and a behavioural model of the hard
// memory controller (sim/ddr_model.v) into the DDR4 canvas; the scan-out's PCIe bursts land in a host memory model
// with scattered chunks. After the logs have been replayed and two more complete passes, the framebuffer must equal
// the reference (last write wins, positions beyond the canvas are ignored); read-backs return the stored colours;
// then the canvas is cleared and must read all black. The memory starts with random contents; the canvas clears
// itself after calibration. Small logs (1024 words), a low replay threshold and short epochs make the rings wrap
// and both replay triggers fire.
module tb_clog;
    reg uclk = 0, sclk = 0, clk = 0, urst_n = 0, cal = 0;
    always #1.875 uclk = ~uclk;
    always #3.103 sclk = ~sclk;
    always #2 clk = ~clk;
    reg          a_v = 0, b_v = 0, clear = 0;
    reg  [20:0]  a_idx = 0, b_idx = 0;
    reg  [23:0]  a_rgb = 0, b_rgb = 0;
    wire         a_pop, b_pop, rb_v;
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
    wire         amm_read, amm_write;
    wire         amm_ready, amm_rdv;
    wire [24:0]  amm_address;
    wire [575:0] amm_wdata;
    wire [575:0] amm_rdata;
    wire [6:0]   amm_bc;
    wire [71:0]  amm_be;
    wire [31:0]  nld;
    canvas_log #(.SCAN_PERIOD(40), .LOGW(10), .THRESH(16), .EPOCHW(12)) dut (.n_ldrop(nld),
                   .a_v(a_v), .a_idx(a_idx), .a_rgb(a_rgb), .a_pop(a_pop), .b_v(b_v), .b_idx(b_idx), .b_rgb(b_rgb), .b_pop(b_pop),
                    .pclr(1'b0), .clear(clear), .sclk(sclk), .rb_req(rb_req), .rb_idx(rb_idx), .rb_v(rb_v), .rb_rgb(rb_rgb),
                    .clk(clk), .on(1'b1), .tbl_lo(tlo), .tbl_hi(thi), .tbl_set(tset),
                    .m_address(ma), .m_burstcount(mbc), .m_writedata(md), .m_byteenable(mbe), .m_write(mw), .m_waitrequest(mwait),
                    .n_pixels(np), .n_bursts(nb), .n_frames(nf),
                    .cal_ok(cal), .uclk(uclk), .urst_n(urst_n), .amm_ready(amm_ready), .amm_read(amm_read), .amm_write(amm_write),
                    .amm_address(amm_address), .amm_readdata(amm_rdata), .amm_writedata(amm_wdata), .amm_burstcount(amm_bc),
                    .amm_byteenable(amm_be), .amm_readdatavalid(amm_rdv));

    ddr_model mm (.uclk(uclk), .amm_ready(amm_ready), .amm_read(amm_read), .amm_write(amm_write), .amm_address(amm_address),
                  .amm_readdata(amm_rdata), .amm_writedata(amm_wdata), .amm_burstcount(amm_bc), .amm_byteenable(amm_be),
                  .amm_readdatavalid(amm_rdv));
    integer      fails = 0;

    // ---------------- host memory model ----------------
    reg  [31:0] mem [0:2097151];
    reg  [31:0] expw [0:2097151];
    integer     left = 0, i, k, n, chunk, target;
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
        while (a_v || b_v) @(posedge uclk);
        repeat (20000) @(posedge uclk);         // sweeper, two epochs and the replay of every region
        target = nf + 2;                        // one complete pass that started after this moment
        while (nf < target) @(posedge clk);
        n = 0;
        for (i = 0; i < NPIX; i = i + 1) if (mem[i] !== expw[i]) begin
            if (n < 5) $display("FAIL %0s: word %0d = %h, expected %h", what, i, mem[i], expw[i]);
            n = n + 1;
        end
        if (n) fails = fails + 1;
        $display("%0s: %0d wrong words, %0d passes, %0d bursts, %0d memory writes, %0d memory reads", what, n, nf, nb, mm.n_wr, mm.n_rd);
    end endtask
    // a source holds its pixel until the canvas pops it
    task send_a; input [20:0] idx; input [23:0] rgb; begin
        a_idx = idx; a_rgb = rgb; a_v = 1;
        if (idx < NPIX) expw[idx] = shade(rgb);
        @(posedge uclk); while (!a_pop) @(posedge uclk);
        #0.2 a_v = 0;
    end endtask
    reg [31:0] r1, r2, r3, r4;
    integer k_b = 0, pa = 0, pb = 0, pin = 0;
    always @(posedge uclk) begin pa = pa + a_pop; pb = pb + b_pop; end
    always @(posedge uclk) if (b_v && b_pop) begin
        if (b_idx < NPIX) expw[b_idx] = shade(b_rgb);
        r3 = $random; r4 = $random;
        #0.2 b_idx = 21'd1048576 + r3[19:0] % 1000000; b_rgb = r4[23:0];
        k_b = k_b + 1;
        if (k_b >= 5000) b_v = 0;
    end
    initial begin
        for (i = 0; i < 2097152; i = i + 1) begin expw[i] = 0; mem[i] = 32'hDEADDEAD; end
        #50 urst_n = 1;
        #100 cal = 1;
        for (i = 0; i < 8; i = i + 1) begin
            @(negedge clk); tlo = i * 32'h300000; thi = 32'd1; tset = {~tset[4], 1'b0, i[2:0]};
            repeat (6) @(posedge clk);
        end
        repeat (20) @(posedge uclk);            // the canvas clears itself after calibration
        #0.2 send_a(21'd0, 24'h800000);         // a pixel that arrives during that clear waits for its end
        send_a(21'd38900, 24'h400000);
        #0.2;                                   // stimulus changes just after the clock edge
        // source A: 20000 scattered pixels as fast as the canvas takes them, some positions twice,
        // while source B offers 5000 pixels of its own (served between A's)
        b_idx = 21'd1048576; b_rgb = 24'h010203; b_v = 1;
        for (n = 0; n < 20000; n = n + 1) begin
            r1 = $random; r2 = $random;
            send_a((n % 7 == 0) ? 21'd12345 : r1[20:0], r2[23:0]);
            if (n % 3 == 0) begin @(posedge uclk); #0.2; end
        end
        // 40000 pixels into one region (5): its log ring wraps several times and is replayed at the threshold,
        // many positions are overwritten within one replay
        for (n = 0; n < 40000; n = n + 1) begin
            r1 = $random; r2 = $random;
            send_a(21'd81920 + r1[13:0], r2[23:0]);
            repeat (2) @(posedge uclk);
            #0.2;
        end
        // all 16 pixels of one word, the first and the last word, one position just beyond the canvas
        for (n = 0; n < 16; n = n + 1) send_a(21'd4800 + n, 24'hA00000 + n);
        send_a(21'd1, 24'hFFFFFF); send_a(NPIX - 1, 24'h123456); send_a(NPIX, 24'hEEEEEE);
        check("after writes");
        rdback(21'd0); rdback(NPIX - 1); rdback(21'd12345); rdback(21'd12346); rdback(21'd4807); rdback(21'd1048579);
        for (n = 0; n < 200; n = n + 1) begin r1 = $random; rdback(r1[20:0] % NPIX); end
        clear = 1;
        for (i = 0; i < 2097152; i = i + 1) expw[i] = 0;
        check("after clear");
        $display("tb_clog: %0d failures, %0d pixels taken (pops A %0d, B %0d), %0d dropped at full logs", fails + mm.fails + (nld != 0), np, pa, pb, nld);
        $finish;
    end
endmodule
