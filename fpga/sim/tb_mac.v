// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// tx_mac -> pcs_tx -> pcs_rx_lane x4 (looped back) -> pcs_rx_align -> rx_mac
// Phase 1: frames of random length (60..1514 bytes) with random gaps and occasional PAUSE frames; every frame must
// arrive byte-exact without CRC errors, PAUSE frames are filtered by rx_mac. Phase 2: minimum-size frames back to
// back, clocks per frame. Plus the smallest inter-frame gap seen on the wire (bytes between T and S).
module tb_mac;
    reg clk = 0; always #3.1 clk = ~clk;
    // ---------------- source
    reg  iv = 0, isop = 0, ieop = 0; reg [5:0] ilb = 32; reg [255:0] id = 0; wire irdy;
    reg  pz_req = 0;
    wire gv, gpop; wire [263:0] gd; wire [31:0] nf, np, dbg, ng;
    tx_mac tm (.clk(clk), .iv(iv), .isop(isop), .ieop(ieop), .ierr(1'b0), .ilb(ilb), .id(id), .irdy(irdy),
               .pause_req(pz_req), .pause_quanta(16'd0), .hold_req(1'b0), .hold_quanta(16'd0), .quantum_cycles(4'd2),
               .src_mac(48'h02CA7A000002), .gv(gv), .gd(gd), .gpop(gpop), .clr(1'b0), .n_frames(nf), .n_pause(np), .dbg(dbg));
    wire [63:0] t0, t1, t2, t3;
    pcs_tx pt (.clk(clk), .no_am(1'b0), .txinv(4'd0), .src_valid(gv), .src_data(gd), .src_pop(gpop),
               .txd0(t0), .txd1(t1), .txd2(t2), .txd3(t3), .n_groups(ng));
    // ---------------- lane skew: every lane delayed by its own number of bits (block lock at different offsets, gearbox
    // slips on different cycles) and whole words, as on a real link
    function [63:0] rev64(input [63:0] v); integer x; begin for (x = 0; x < 64; x = x + 1) rev64[x] = v[x]; end endfunction
    reg [64*5-1:0] h0 = 0, h1 = 0, h2 = 0, h3 = 0;
    always @(posedge clk) begin h0 <= {t0, h0[64*5-1:64]}; h1 <= {t1, h1[64*5-1:64]}; h2 <= {t2, h2[64*5-1:64]}; h3 <= {t3, h3[64*5-1:64]}; end
    wire [63:0] s0 = h0[64*4 - `SK0 +: 64], s1 = h1[64*4 - `SK1 +: 64], s2 = h2[64*4 - `SK2 +: 64], s3 = h3[64*4 - `SK3 +: 64];
    // ---------------- receive
    wire [3:0] lval, lam, llock; wire [263:0] lblk; wire [7:0] lml; wire [31:0] c0 [0:11];
    pcs_rx_lane r0 (.clk(clk), .rxd(s0), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(lval[0]), .blk(lblk[65:0]),    .is_am(lam[0]), .am_lane(lml[1:0]), .lock(llock[0]), .cnt_am(c0[0]), .cnt_bad(c0[1]), .cnt_blk(c0[2]));
    pcs_rx_lane r1 (.clk(clk), .rxd(s1), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(lval[1]), .blk(lblk[131:66]),  .is_am(lam[1]), .am_lane(lml[3:2]), .lock(llock[1]), .cnt_am(c0[3]), .cnt_bad(c0[4]), .cnt_blk(c0[5]));
    pcs_rx_lane r2 (.clk(clk), .rxd(s2), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(lval[2]), .blk(lblk[197:132]), .is_am(lam[2]), .am_lane(lml[5:4]), .lock(llock[2]), .cnt_am(c0[6]), .cnt_bad(c0[7]), .cnt_blk(c0[8]));
    pcs_rx_lane r3 (.clk(clk), .rxd(s3), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(lval[3]), .blk(lblk[263:198]), .is_am(lam[3]), .am_lane(lml[7:6]), .lock(llock[3]), .cnt_am(c0[9]), .cnt_bad(c0[10]), .cnt_blk(c0[11]));
    wire agv, aligned; wire [263:0] agd; wire [7:0] lmap; wire [31:0] nloss, namg;
    pcs_rx_align al (.clk(clk), .lclk({4{clk}}), .lval(lval), .lblk(lblk), .lam(lam), .lamlane(lml), .llock(llock), .clr(1'b0),
                     .gvalid(agv), .gdata(agd), .aligned(aligned), .lanemap(lmap), .n_align_loss(nloss), .n_amgroups(namg));
    wire fv, fsop, feop, ferr; wire [255:0] fd; wire [5:0] flb; wire [31:0] rf, rcrc, rctrl, rshort; wire pzv; wire [15:0] pzq;
    rx_mac rm (.clk(clk), .gvalid(agv), .gdata(agd), .clr(1'b0), .fv(fv), .fd(fd), .fsop(fsop), .feop(feop), .ferr(ferr), .flb(flb),
               .n_frames(rf), .n_crc_err(rcrc), .n_ctrl(rctrl), .n_short(rshort), .pz_valid(pzv), .pz_quanta(pzq));

    // ---------------- frames: byte store of everything sent
    localparam NF = `NFR + 320;
    reg [7:0] mem [0:2000000]; integer flen [0:NF-1]; integer fofs [0:NF-1];
    integer nsent = 0, nrecv = 0, errs = 0, seed = 11, i, j, w, L, gap;
    // gap measurement on the wire: idle bytes between a T block and the next S block (logical lane order, before AMs)
    integer gapb = 0, mingap = 1000, infr = 0, kk, ty;
    always @(posedge clk) if (gv && gpop) for (kk = 0; kk < 4; kk = kk + 1) begin
        ty = gd[66*kk +: 8] ; if (gd[66*kk+64 +: 2] == 2'b01) ty = -1;
        if (ty == 8'h78) begin if (!infr && gapb < mingap && nsent > 1) mingap = gapb; infr = 1; end
        else if (ty == 8'h1E) begin if (!infr) gapb = gapb + 8; end
        else if (ty >= 0) begin       // T block: its idle bytes start the gap
            infr = 0;
            case (ty) 8'h87: gapb = 7; 8'h99: gapb = 6; 8'hAA: gapb = 5; 8'hB4: gapb = 4; 8'hCC: gapb = 3; 8'hD2: gapb = 2; 8'hE1: gapb = 1; default: gapb = 0; endcase
        end
    end
    // receiver: collect each frame, compare with the frame of the same index (and say which neighbour it matches)
    integer rlen = 0, k2, cand, dm;
    reg [7:0] rbuf [0:2047];
    function integer diff(input integer fi);
        integer x; begin diff = 0; if (fi < 0 || fi >= nsent || flen[fi] != rlen) diff = 9999; else for (x = 0; x < rlen; x = x + 1) if (rbuf[x] !== mem[fofs[fi] + x]) diff = diff + 1; end
    endfunction
    always @(posedge clk) if (fv) begin
        if (fsop) rlen = 0;
        for (k2 = 0; k2 < 32; k2 = k2 + 1) if (k2 < (feop ? flb : 32)) begin rbuf[rlen] = fd[8*k2 +: 8]; rlen = rlen + 1; end
        if (feop) begin
            dm = diff(nrecv);
            if (ferr || dm) begin
                errs = errs + 1;
                if (errs < 8) begin
                    $write("frame %0d: len %0d want %0d, %0d bytes differ, err %0d;", nrecv, rlen, flen[nrecv], dm, ferr);
                    for (cand = nrecv - 3; cand <= nrecv + 3; cand = cand + 1) if (cand != nrecv && diff(cand) == 0) $write(" matches frame %0d", cand);
                    $write("\n");
                end
            end
            nrecv = nrecv + 1;
        end
    end
    task send(input integer len);
        integer off, b;
        begin
            fofs[nsent] = (nsent == 0) ? 0 : fofs[nsent - 1] + flen[nsent - 1];
            flen[nsent] = len;
            for (b = 0; b < len; b = b + 1) mem[fofs[nsent] + b] = (b < 6) ? 8'h02 : $random(seed);
            mem[fofs[nsent] + 12] = 8'h08; mem[fofs[nsent] + 13] = 8'h00;
            off = 0;
            while (off < len) begin                   // drive at the falling edge; irdy is stable there for the next rising edge
                @(negedge clk);
                iv = 1; isop = (off == 0); ieop = (off + 32 >= len); ilb = (off + 32 >= len) ? len - off : 32;
                for (b = 0; b < 32; b = b + 1) id[8*b +: 8] = (off + b < len) ? mem[fofs[nsent] + off + b] : 8'h00;
                while (!irdy) @(negedge clk);
                @(posedge clk);
                off = off + 32;
            end
            nsent = nsent + 1;                        // iv stays up: the caller drops it before a gap (idle task)
        end
    endtask
    // input monitor: every word accepted by tx_mac (iv && irdy at the rising edge) against the frame store
    integer acc_f = 0, acc_o = 0, acc_bad = 0, bb2, wrong;
    always @(posedge clk) if (iv && irdy) begin
        if (isop) acc_o = 0;
        wrong = 0;
        for (bb2 = 0; bb2 < 32; bb2 = bb2 + 1) if (acc_o + bb2 < flen[acc_f] && id[8*bb2 +: 8] !== mem[fofs[acc_f] + acc_o + bb2]) wrong = 1;
        if (wrong && acc_bad < 5) $display("t=%0t input word %0d of frame %0d wrong (sop %0d eop %0d)", $time, acc_o / 32, acc_f, isop, ieop);
        if (wrong) acc_bad = acc_bad + 1;
        acc_o = acc_o + 32;
        if (ieop) acc_f = acc_f + 1;
    end
    task idle(input integer n); begin @(negedge clk); iv = 0; isop = 0; ieop = 0; repeat (n) @(posedge clk); end endtask
    integer t0c, nf0;
    initial begin
        wait (aligned); repeat (100) @(posedge clk);
        $display("aligned, lane map %b", lmap);
        for (i = 0; i < 300; i = i + 1) begin
            L = ($random(seed) & 1) ? 60 + ($random(seed) & 63) : 60 + (($random(seed) & 32'h7fffffff) % 1455);
            send(L);
            gap = $random(seed) & 3; if (gap == 3) gap = $random(seed) & 15; else gap = 0;
            if (gap) idle(gap);
            if (i % 37 == 5) begin idle(0); pz_req = 1; @(negedge clk); pz_req = 0; end
        end
        // phase 2: 60-byte frames back to back
        idle(200);
        nf0 = nsent; t0c = $time;
        for (i = 0; i < `NFR; i = i + 1) send(60);
        $display("phase 2: %0d minimum frames in %0.2f clocks each", nsent - nf0, ($time - t0c) / 6.2 / (nsent - nf0));
        idle(400);
        $display("input: %0d frames accepted, %0d wrong words", acc_f, acc_bad);
        $display("sent %0d frames (+%0d PAUSE), received %0d (rx_mac: %0d frames, %0d CRC errors, %0d control), errors %0d, smallest gap %0d bytes",
                 nsent, np, nrecv, rf, rcrc, rctrl, errs, mingap);
        $finish;
    end
    initial begin #50000000; $display("TIMEOUT sent %0d received %0d", nsent, nrecv); $finish; end
endmodule
