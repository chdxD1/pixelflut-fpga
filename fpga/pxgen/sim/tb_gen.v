`timescale 1ns/1ps
// Testbench for pxgen_core: a stand-in for tx_mac (one word per cycle, random stalls, a few idle cycles after every
// frame), every frame written as one hex line to frames.txt for check.py.
module tb_gen;
    reg clk = 0; always #3.1 clk = ~clk;
    reg run = 0, syn = 0, clr = 0;
    reg mode_tcp = `MODE, order_col = `ORDER, cont = `CONT;
    wire ov, osop, oeop; wire [5:0] olb; wire [255:0] od;
    reg  rdy = 1;
    wire [31:0] nf, np, npass, nst, ncy; wire [7:0] ep; wire busy;
    pxgen_core #(.NCONN(8)) dut (.clk(clk), .link_down(1'b0), .run(run), .syn_tog(syn), .clr_tog(clr),
        .mode_tcp(mode_tcp), .order_col(order_col), .cont(cont),
        .dmac(48'h02CA7A000001), .smac(48'h02CA7A000002), .sip4(32'h0A0000C8), .dip4(32'h0A000001),
        .sport0(16'd50000), .dport(16'd1234), .pfx(64'h2001_0db8_0000_0001), .sip6(128'h2001_0db8_0000_0000_0000_0000_0000_00c8),
        .x0(16'd`X0), .y0(16'd`Y0), .w(16'd`W), .h(16'd`H), .x0b(16'h`X0B), .y0b(16'h`Y0B), .nconn(8'd`NC), .gap(16'd0),
        .seed(24'hA5C33C), .isn(32'h1000_0000),
        .ov(ov), .osop(osop), .oeop(oeop), .olb(olb), .od(od), .ordy(rdy),
        .epoch_o(ep), .busy(busy), .n_frames(nf), .n_pixels(np), .n_passes(npass), .n_stall(nst), .n_cycles(ncy));
    integer f, i, nfr = 0, idle = 0, seed = 7;
    reg [8*1600-1:0] buf_; integer blen = 0;
    // tx_mac stand-in: random stalls inside frames, three idle cycles after a frame
    always @(posedge clk) begin
        if (idle > 0) begin idle <= idle - 1; rdy <= (idle == 1); end
        else rdy <= `STALL ? (($random(seed) % 5) != 0) : 1;
        if (ov && rdy) begin
            if (osop) blen = 0;
            for (i = 0; i < 32; i = i + 1) if (i < (oeop ? olb : 32)) begin buf_[8*blen +: 8] = od[8*i +: 8]; blen = blen + 1; end
            if (oeop) begin
                for (i = 0; i < blen; i = i + 1) $fwrite(f, "%02x", buf_[8*i +: 8]);
                $fwrite(f, "\n"); nfr = nfr + 1; idle <= 3; rdy <= 0;
            end
        end
    end
    initial begin
        f = $fopen("frames.txt", "w");
        repeat (10) @(posedge clk);
        if (`MODE) begin syn = 1; repeat (2000) @(posedge clk); end
        run = 1;
        repeat (`CYCLES) @(posedge clk);
        $display("frames %0d (counter %0d) pixels %0d passes %0d stalls %0d cycles %0d busy %0d epoch %0d", nfr, nf, np, npass, nst, ncy, busy, ep);
        $fclose(f); $finish;
    end
endmodule
