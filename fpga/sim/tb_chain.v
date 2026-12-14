// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// End to end: a client's frames (sim/chain_in.txt from tcp_gen.py chaingen: ARP, neighbour solicitation, pixelflut-v6,
// pingxelflut, TCP over IPv4 and IPv6) go through tx_mac -> pcs_tx -> lanes -> pcs_rx -> rx_mac into pxcore; its
// replies come back through a second MAC/PCS chain, its canvas lives in a model of the memory controller
// (sim/ddr_model.v), and the scan-out's PCIe writes land in a host memory model. After two complete passes the
// framebuffer words that are not black and the reply frames go to sim/chain_out.txt for tcp_gen.py chaincheck.
module tb_chain;
    reg clk = 0, cp = 0, uclk = 0;
    always #3.103 clk = ~clk;          // 161 MHz MAC clock (both directions)
    always #2 cp = ~cp;                // 250 MHz PCIe application clock
    always #1.875 uclk = ~uclk;        // 266.67 MHz memory clock

    // one direction of the link: frame words -> tx_mac -> pcs_tx -> pcs_rx_lane x4 -> pcs_rx_align -> rx_mac -> frame words
    `define LINK(N, IV, ISOP, IEOP, IERR, ILB, ID, IRDY, FV, FSOP, FEOP, FERR, FLB, FD, AL) \
    wire N``gv, N``gpop, N``agv, AL; wire [263:0] N``gd, N``agd, N``blk; wire [63:0] N``l [0:3]; wire [3:0] N``av, N``aam, N``alk; wire [7:0] N``aml; \
    tx_mac N``tx (.clk(clk), .iv(IV), .isop(ISOP), .ieop(IEOP), .ierr(IERR), .ilb(ILB), .id(ID), .irdy(IRDY), .pause_req(1'b0), .pause_quanta(16'd0), \
                  .hold_req(1'b0), .hold_quanta(16'd0), .quantum_cycles(4'd2), .src_mac(48'd0), .gv(N``gv), .gd(N``gd), .gpop(N``gpop), .clr(1'b0), .n_frames(), .n_pause(), .dbg()); \
    pcs_tx N``p (.clk(clk), .no_am(1'b0), .txinv(4'b0), .src_valid(N``gv), .src_data(N``gd), .src_pop(N``gpop), .txd0(N``l[0]), .txd1(N``l[1]), .txd2(N``l[2]), .txd3(N``l[3]), .n_groups()); \
    genvar N``i; generate for (N``i = 0; N``i < 4; N``i = N``i + 1) begin : N``ra \
        pcs_rx_lane u (.clk(clk), .rxd(N``l[N``i]), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(N``av[N``i]), .blk(N``blk[66*N``i +: 66]), .is_am(N``aam[N``i]), \
                       .am_lane(N``aml[2*N``i +: 2]), .lock(N``alk[N``i]), .cnt_am(), .cnt_bad(), .cnt_blk()); \
    end endgenerate \
    pcs_rx_align N``al (.clk(clk), .lclk({4{clk}}), .lval(N``av), .lblk(N``blk), .lam(N``aam), .lamlane(N``aml), .llock(N``alk), .clr(1'b0), .gvalid(N``agv), .gdata(N``agd), \
                        .aligned(AL), .lanemap(), .n_align_loss(), .n_amgroups()); \
    rx_mac N``rx (.clk(clk), .gvalid(N``agv), .gdata(N``agd), .clr(1'b0), .fv(FV), .fd(FD), .fsop(FSOP), .feop(FEOP), .ferr(FERR), .flb(FLB), \
                  .n_frames(), .n_crc_err(), .n_ctrl(), .n_short(), .pz_valid(), .pz_quanta());

    // client -> card
    reg          sv = 0, ssop = 0, seop = 0, serr = 0;
    reg  [5:0]   slb = 0;
    reg  [255:0] sd = 0;
    wire         srdy, fv, fsop, feop, ferr;
    wire [5:0]   flb;
    wire [255:0] fd;
    `LINK(c2s, sv, ssop, seop, serr, slb, sd, srdy, fv, fsop, feop, ferr, flb, fd, al_c2s)
    // card -> client
    wire         mv, msop, meop, merr, mrdy, rv, rsop, reop, rerr;
    wire [5:0]   mlb, rlb;
    wire [255:0] md, rd;
    `LINK(s2c, mv, msop, meop, merr, mlb, md, mrdy, rv, rsop, reop, rerr, rlb, rd, al_s2c)

    reg  [31:0]  dlo = 0, dhi = 0, dset = 0;
    wire [63:0]  ma;
    wire [5:0]   mbc;
    wire [127:0] mwd;
    wire [15:0]  mbe;
    wire         mw;
    reg          mwait = 0;
    wire [31:0]  c_v6, c_ping, c_arp, c_nd, c_rxv6, c_rxoth, c_txrep, c_rqdrop, tr_in, tr_drop, tr_lvl, tr_out, c_syn, c_tpx, c_tbytes, tt_in, tt_drop,
                 c_adrop, c_aoob, c_bdrop, c_boob, c_bursts, c_pixels, fb_dbg;
    wire         amm_ready, amm_read, amm_write, amm_rdv;
    wire [24:0]  amm_address;
    wire [575:0] amm_rdata, amm_wdata;
    wire [6:0]   amm_bc;
    wire [71:0]  amm_be;
    reg          urst_n = 0;
    initial #40 urst_n = 1;
    ddr_model mm (.uclk(uclk), .amm_ready(amm_ready), .amm_read(amm_read), .amm_write(amm_write), .amm_address(amm_address),
                  .amm_readdata(amm_rdata), .amm_writedata(amm_wdata), .amm_burstcount(amm_bc), .amm_byteenable(amm_be),
                  .amm_readdatavalid(amm_rdv));
    wire [31:0]  c_ldrop;
    pxcore #(.NCONN(4), .TRXDEPTH(8192), .SCAN_PERIOD(40), .LOGW(10), .THRESH(16), .EPOCHW(12)) dut (.c_ldrop(c_ldrop),
        .ddr_cal_ok(urst_n), .uclk(uclk), .urst_n(urst_n), .amm_ready(amm_ready), .amm_read(amm_read), .amm_write(amm_write), .amm_address(amm_address),
        .amm_readdata(amm_rdata), .amm_writedata(amm_wdata), .amm_burstcount(amm_bc), .amm_byteenable(amm_be), .amm_readdatavalid(amm_rdv),
        .rclk(clk), .tclk(clk), .coreclk(cp), .link_down(!al_c2s), .xcvr_reset(1'b0), .lclr(1'b0), .pclr(1'b0), .canvas_clr(1'b0),
        .my_mac(48'h02CA7A000002), .ip4({8'd10, 8'd0, 8'd0, 8'd1}), .my_ip6(128'h2001_0db8_0000_0000_0000_0000_0000_0001), .px_prefix(128'h2001_0db8_0000_0000_0000_0000_0000_0000), .plen_r(32'd64), .port_r(32'd1234),
        .width(16'd1920), .height(16'd1080), .resp_en(1'b1), .v6_en(1'b1), .ping_en(1'b1), .tcp_en(1'b1), .fb_en(1'b1), .prefix_chk(1'b1), .ndp_pfx(1'b1),
        .dma_lo(dlo), .dma_hi(dhi), .dma_set(dset), .tgen(32'd0),
        .fv(fv), .fsop(fsop), .feop(feop), .ferr(ferr), .flb(flb), .fd(fd),
        .mv(mv), .msop(msop), .meop(meop), .merr(merr), .mlb(mlb), .md(md), .mrdy(mrdy),
        .m_address(ma), .m_burstcount(mbc), .m_writedata(mwd), .m_byteenable(mbe), .m_write(mw), .m_waitrequest(mwait),
        .c_v6(c_v6), .c_ping(c_ping), .c_arp(c_arp), .c_nd(c_nd), .c_rxv6(c_rxv6), .c_rxoth(c_rxoth), .c_txrep(c_txrep), .c_rqdrop(c_rqdrop),
        .tr_in(tr_in), .tr_drop(tr_drop), .tr_lvl(tr_lvl), .tr_out(tr_out), .c_syn(c_syn), .c_tpx(c_tpx), .c_tbytes(c_tbytes), .tt_in(tt_in), .tt_drop(tt_drop),
        .c_adrop(c_adrop), .c_aoob(c_aoob), .c_bdrop(c_bdrop), .c_boob(c_boob), .c_bursts(c_bursts), .c_pixels(c_pixels), .fb_dbg(fb_dbg));

    // host memory: chunk n at 0x1_0000_0000 + n * 0x300000
    reg  [7:0]  mem [0:8388607];
    integer     left = 0, k, chunk, fi, fo, r, len, err, pos, m, b, q, target;
    reg  [63:0] addr, rel;
    always @(posedge cp) mwait <= ($random & 7) == 0;
    always @(posedge cp) if (mw && !mwait) begin
        if (left == 0) begin addr = ma; left = mbc; end
        rel = addr - 64'h1_0000_0000;
        chunk = rel / 64'h300000;
        for (k = 0; k < 16; k = k + 1) if (mbe[k])
            mem[chunk * 1048576 + (rel % 64'h300000) + k] = mwd[8*k +: 8];
        addr = addr + 16;
        left = left - 1;
    end
    // reply frames as the client receives them
    always @(posedge clk) if (rv) begin
        if (rsop) $fwrite(fo, "F ");
        for (q = 0; q < (reop ? rlb : 32); q = q + 1) $fwrite(fo, "%02x", rd[8*q +: 8]);
        if (reop && rerr) $fwrite(fo, " BAD");
        if (reop) $fwrite(fo, "\n");
    end
    reg [7:0] fr [0:2047];
    initial begin
        for (m = 0; m < 8388608; m = m + 1) mem[m] = 8'h00;
        fi = $fopen("sim/chain_in.txt", "r");
        fo = $fopen("sim/chain_out.txt", "w");
        for (m = 0; m < 8; m = m + 1) begin
            @(negedge cp); dlo = m * 32'h300000; dhi = 32'd1; dset = {23'd0, 1'b1, 3'd0, ~dset[4], 1'b0, m[2:0]};
            repeat (6) @(posedge cp);
        end
        wait (al_c2s && al_s2c);
        while (fb_dbg == 0) @(posedge cp);     // the canvas clears itself first; the first scan pass starts after that
        repeat (50) @(posedge clk);
        while ($fscanf(fi, "%d %d", err, len) == 2) begin
            for (m = 0; m < len; m = m + 1) begin r = $fscanf(fi, "%h", b); fr[m] = b; end
            pos = 0;
            while (pos < len) begin
                @(negedge clk);
                sv = 1; ssop = (pos == 0); seop = (len - pos <= 32); slb = seop ? len - pos : 32; serr = seop && err;
                for (m = 0; m < 32; m = m + 1) sd[8*m +: 8] = (pos + m < len) ? fr[pos + m] : 8'h00;
                @(posedge clk);
                while (!srdy) @(posedge clk);
                pos = pos + 32;
            end
            @(negedge clk); sv = 0;
        end
        repeat (20000) @(posedge clk);         // sweeper, epochs and the replay of the region logs
        target = fb_dbg + 2;                // one complete pass that started after the last pixel
        while (fb_dbg < target) @(posedge cp);
        for (m = 0; m < 2097152; m = m + 1) if ({mem[4*m+3], mem[4*m+2], mem[4*m+1], mem[4*m]} != 32'd0) $fwrite(fo, "M %0d %02x%02x%02x%02x\n", m, mem[4*m+3], mem[4*m+2], mem[4*m+1], mem[4*m]);
        $fclose(fo);
        $display("tb_chain: v6 %0d ping %0d arp %0d nd %0d replies %0d | tcp syn %0d px %0d fifo in %0d drop %0d | pixels %0d in %0d bursts, drops %0d/%0d oob %0d/%0d",
                 c_v6, c_ping, c_arp, c_nd, c_txrep, c_syn, c_tpx, tr_in, tr_drop, c_pixels, c_bursts, c_adrop, c_bdrop, c_aoob, c_boob);
        if (mm.fails) $display("FAIL: %0d memory model errors", mm.fails);
        $finish;
    end
endmodule
