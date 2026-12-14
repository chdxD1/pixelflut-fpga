// SPDX-License-Identifier: MIT
// =====================================================================================================================
// pxcore.v - the Pixelflut datapath between the MAC and the PCIe link
//
//   rx_mac --fw--+-> pxrx --pixels------------------> px_in A --+
//   (rclk)       |     \--reply requests--> pxtx --+            +--> fbwr --Avalon-MM writes--> hip.txs (coreclk)
//                +-> [TCP to my MAC] fw_fifo        |            |
//                          -> tcpeng --pixels-------|-> px_in B -+
//                                \--> fw_fifo -----+--> fw_arb --fw--> tx_mac (tclk)
//
// The top level (pixelflut.v) wraps this with the PCS, the MACs and the Platform Designer system; sim/tb_chain.v
// wraps it with a MAC loop and a host memory model. Module headers: pxrx.v, pxtx.v, tcpeng.v, fbwr.v.
// Configuration inputs are static while traffic runs. Counters are 32 bits; lclr (toggle) clears the TCP receive
// FIFO's, pclr (toggle) all others.
// =====================================================================================================================
module pxcore #(
    parameter NCONN = 32,                       // TCP connections
    parameter CANVAS = 1                        // back end: 1 = canvas on the card + scan-out (canvas.v), 0 = direct writes (fbwr.v)
) (
    input  wire         rclk, tclk, coreclk,    // receive MAC clock, transmit MAC clock, PCIe application clock
    input  wire         link_down,              // lanes not aligned or transceiver in reset: FIFOs written in rclk are cleared
    input  wire         xcvr_reset,             // transceiver reset: the other FIFOs are cleared
    input  wire         lclr, pclr,             // counter clears (toggles)
    input  wire         canvas_clr,             // clear the canvas on the card (toggle; canvas back end only)
    // configuration
    input  wire [47:0]  my_mac,                 // wire order: [47:40] is the first byte
    input  wire [31:0]  ip4,
    input  wire [127:0] my_ip6,
    input  wire [127:0] px_prefix,              // pixel prefix
    input  wire [31:0]  plen_r, port_r,         // its length, TCP port
    input  wire [15:0]  width, height,
    input  wire         resp_en, v6_en, ping_en, tcp_en, fb_en, prefix_chk, ndp_pfx,
    input  wire [31:0]  dma_lo, dma_hi, dma_set,   // framebuffer chunk table write (see fbwr.v)
    input  wire [31:0]  tgen,                   // test pixel generator: [8:0] pixels per 256 rclk cycles (0 = off, 256 = every
                                                // cycle = 161 M pixels/s), [16] 0 = scattered, 1 = rows in order
    // frames from rx_mac (rclk)
    input  wire         fv, fsop, feop, ferr,
    input  wire [5:0]   flb,
    input  wire [255:0] fd,
    // frames to tx_mac (tclk)
    output wire         mv, msop, meop, merr,
    output wire [5:0]   mlb,
    output wire [255:0] md,
    input  wire         mrdy,
    // Avalon-MM write master to hip.txs (coreclk)
    output wire [63:0]  m_address,
    output wire [5:0]   m_burstcount,
    output wire [127:0] m_writedata,
    output wire [15:0]  m_byteenable,
    output wire         m_write,
    input  wire         m_waitrequest,
    // counters
    output wire [31:0]  c_v6, c_ping, c_arp, c_nd, c_rxv6, c_rxoth,     // pxrx
    output wire [31:0]  c_txrep, c_rqdrop,                              // pxtx: replies sent, requests dropped
    output wire [31:0]  tr_in, tr_drop, tr_lvl, tr_out,                 // TCP receive FIFO
    output wire [31:0]  c_syn, c_tpx, c_tbytes, tt_in, tt_drop,         // tcpeng; its reply FIFO
    output wire [31:0]  c_adrop, c_aoob, c_bdrop, c_boob,               // px_in A / B
    output wire [31:0]  c_bursts, c_pixels, fb_dbg                      // back end: PCIe bursts, pixels written, canvas: passes / direct: debug
);
    // ------------------------------------------------------------------
    // Receive side (rclk): classifier, TCP filter
    // ------------------------------------------------------------------
    // pixels and reply requests from the connectionless protocols
    wire         apx_v, rq_v;
    wire [15:0]  apx_x, apx_y;
    wire [23:0]  apx_rgb;
    wire [1:0]   rq_kind;
    wire [47:0]  rq_dmac;
    wire [31:0]  rq_spa;
    wire [127:0] rq_src6, rq_tgt6;
    pxrx prx (.clk(rclk), .clr(pclr), .my_mac(my_mac), .my_ip4(ip4), .my_ip6(my_ip6), .px_prefix(px_prefix), .prefix_len(plen_r[7:0]), .width(width),
              .resp_en(resp_en), .v6_en(v6_en), .ping_en(ping_en), .prefix_chk(prefix_chk), .ndp_pfx(ndp_pfx),
              .fv(fv), .fd(fd), .fsop(fsop), .feop(feop), .ferr(ferr), .flb(flb),
              .px_v(apx_v), .px_x(apx_x), .px_y(apx_y), .px_rgb(apx_rgb),
              .rq_v(rq_v), .rq_kind(rq_kind), .rq_dmac(rq_dmac), .rq_spa(rq_spa), .rq_src6(rq_src6), .rq_tgt6(rq_tgt6),
              .n_v6(c_v6), .n_ping(c_ping), .n_arp(c_arp), .n_nd(c_nd), .n_rxv6(c_rxv6), .n_rxother(c_rxoth));

    // TCP filter: the first word of a frame shows the destination MAC, the ethertype and the IP protocol (IPv4
    // byte 23, IPv6 next header byte 20); frames to my MAC that carry TCP go to the engine, which checks the rest
    wire         tf_tcp4 = (fd[8*12 +: 16] == 16'h0008) && (fd[8*23 +: 8] == 8'd6);
    wire         tf_tcp6 = (fd[8*12 +: 16] == 16'hDD86) && (fd[8*20 +: 8] == 8'd6);
    wire         tf_mine = (fd[47:0] == {my_mac[7:0], my_mac[15:8], my_mac[23:16], my_mac[31:24], my_mac[39:32], my_mac[47:40]});
    reg          tf_keep_r = 1'b0;
    wire         tf_keep = fsop ? (tcp_en && tf_mine && (tf_tcp4 || tf_tcp6)) : tf_keep_r;
    always @(posedge rclk) if (fv && fsop) tf_keep_r <= tf_keep;
    wire         tiv, tisop, tieop, tierr, tirdy;    // TCP frames, tclk side
    wire [5:0]   tilb;
    wire [255:0] tid;
    fw_fifo #(.DEPTH(4096)) trx (.wclk(rclk), .wclr(lclr), .arst(link_down), .iv(fv && tf_keep), .isop(fsop), .ieop(feop), .ierr(ferr), .ilb(flb), .id(fd),
                                 .idesc(199'd0), .n_in(tr_in), .n_drop(tr_drop), .n_level(tr_lvl),
                                 .rclk(tclk), .rclr(lclr), .ov(tiv), .osop(tisop), .oeop(tieop), .oerr(tierr), .olb(tilb), .od(tid), .odesc(),
                                 .ordy(tirdy), .n_out(tr_out), .dbg());

    // ------------------------------------------------------------------
    // Transmit side (tclk): TCP engine, reply builder, arbiter
    // ------------------------------------------------------------------
    wire         tov, tosop, toeop;                  // TCP engine output (one word per pulse)
    wire [5:0]   tolb;
    wire [255:0] tod;
    wire         rd_req, rd_v;                       // canvas read-back for "PX x y"
    wire [15:0]  rd_x, rd_y;
    wire [23:0]  rd_rgb;
    wire         bpx_v;                              // pixels from TCP
    wire [15:0]  bpx_x, bpx_y;
    wire [23:0]  bpx_rgb;
    tcpeng #(.NCONN(NCONN), .WIN(16'd4096)) tcp (.clk(tclk), .clr(pclr), .en(tcp_en), .my_mac(my_mac), .my_ip4(ip4), .my_ip6(my_ip6), .port(port_r[15:0]),
                             .width(width), .height(height),
                             .iv(tiv), .isop(tisop), .ieop(tieop), .ierr(tierr), .ilb(tilb), .id(tid), .irdy(tirdy),
                             .ov(tov), .osop(tosop), .oeop(toeop), .olb(tolb), .od(tod),
                             .px_v(bpx_v), .px_x(bpx_x), .px_y(bpx_y), .px_rgb(bpx_rgb),
                             .rd_req(rd_req), .rd_x(rd_x), .rd_y(rd_y), .rd_v(rd_v), .rd_rgb(rd_rgb),
                             .n_syn(c_syn), .n_px(c_tpx), .n_bytes(c_tbytes));
    // the engine builds its frames slowly: store and forward so tx_mac gets them without gaps
    wire         sv0, ssop0, seop0, serr0, srdy0;
    wire [5:0]   slb0;
    wire [255:0] sd0;
    fw_fifo #(.DEPTH(1024)) ttx (.wclk(tclk), .wclr(pclr), .arst(xcvr_reset), .iv(tov), .isop(tosop), .ieop(toeop), .ierr(1'b0), .ilb(tolb), .id(tod),
                                 .idesc(199'd0), .n_in(tt_in), .n_drop(tt_drop), .n_level(),
                                 .rclk(tclk), .rclr(pclr), .ov(sv0), .osop(ssop0), .oeop(seop0), .oerr(serr0), .olb(slb0), .od(sd0), .odesc(),
                                 .ordy(srdy0), .n_out(), .dbg());
    // ARP replies, neighbour advertisements, ping size responses
    wire         sv1, ssop1, seop1, srdy1;
    wire [5:0]   slb1;
    wire [255:0] sd1;
    pxtx ptx (.wclk(rclk), .rq_v(rq_v), .rq_kind(rq_kind), .rq_dmac(rq_dmac), .rq_spa(rq_spa), .rq_src6(rq_src6), .rq_tgt6(rq_tgt6),
              .clk(tclk), .arst(link_down), .clr(pclr), .my_mac(my_mac), .my_ip4(ip4), .width(width), .height(height),
              .ov(sv1), .osop(ssop1), .oeop(seop1), .olb(slb1), .od(sd1), .ordy(srdy1), .n_sent(c_txrep), .n_drop(c_rqdrop));
    // replies have priority between frames
    fw_arb arb (.clk(tclk), .v0(sv0), .sop0(ssop0), .eop0(seop0), .err0(serr0), .lb0(slb0), .d0(sd0), .desc0(199'd0), .rdy0(srdy0),
                .v1(sv1), .sop1(ssop1), .eop1(seop1), .err1(1'b0), .lb1(slb1), .d1(sd1), .desc1(199'd0), .rdy1(srdy1),
                .ov(mv), .osop(msop), .oeop(meop), .oerr(merr), .olb(mlb), .od(md), .odesc(), .ordy(mrdy));

    // ------------------------------------------------------------------
    // Back end: both pixel sources -> canvas on the card -> host (or direct PCIe writes)
    // ------------------------------------------------------------------
    wire         fb_on = fb_en && dma_set[8];        // the writer runs only while the driver has marked the chunk table valid
    // Test pixel generator (rclk): measures what the PCIe link takes without a 40G traffic source. Scattered mode
    // draws x / y from an LFSR (folded into the canvas), row mode walks the canvas with a colour that changes per frame.
    reg  [8:0]   tg_acc = 9'd0;
    reg          tg_v = 1'b0;
    reg  [31:0]  tg_lfsr = 32'hACE1_2468;
    reg  [15:0]  tg_x = 16'd0, tg_y = 16'd0, tg_sx = 16'd0, tg_sy = 16'd0;
    reg  [23:0]  tg_rgb = 24'd0;
    reg  [7:0]   tg_frame = 8'd0;
    wire [9:0]   tg_sum = {1'b0, tg_acc} + {1'b0, tgen[8:0]};
    always @(posedge rclk) begin
        tg_acc <= tgen[8] ? 9'd0 : {1'b0, tg_sum[7:0]};
        tg_v <= (tgen[8:0] != 9'd0) && (tgen[8] || tg_sum[8]);
        tg_lfsr <= {tg_lfsr[30:0], 1'b0} ^ (tg_lfsr[31] ? 32'h04C1_1DB7 : 32'd0);
        if (tgen[16]) begin
            tg_x <= tg_sx;
            tg_y <= tg_sy;
            tg_rgb <= {tg_sx[7:0] + tg_frame, tg_sy[7:0], tg_frame};
            if (tg_v) begin
                tg_sx <= (tg_sx + 16'd1 >= width) ? 16'd0 : tg_sx + 16'd1;
                if (tg_sx + 16'd1 >= width) begin
                    tg_sy <= (tg_sy + 16'd1 >= height) ? 16'd0 : tg_sy + 16'd1;
                    if (tg_sy + 16'd1 >= height) tg_frame <= tg_frame + 8'd1;
                end
            end
        end
        else begin
            tg_x <= (tg_lfsr[10:0] >= 11'd1920) ? {6'd0, tg_lfsr[9:0]} : {5'd0, tg_lfsr[10:0]};
            tg_y <= (tg_lfsr[21:12] >= 10'd1080) ? {7'd0, tg_lfsr[20:12]} : {6'd0, tg_lfsr[21:12]};
            tg_rgb <= tg_lfsr[31:8];
        end
    end
    wire         a_v = tg_v || apx_v;                // the generator has priority over received pixels while it runs
    wire [15:0]  a_x = tg_v ? tg_x : apx_x, a_y = tg_v ? tg_y : apx_y;
    wire [23:0]  a_rgb = tg_v ? tg_rgb : apx_rgb;
    wire [31:0]  n_frames;
    wire         ri_v;                               // read-back position inside the canvas
    wire [20:0]  ri_idx;
    px_idx pr (.clk(tclk), .clr(pclr), .en(1'b1), .width(width), .height(height), .px_v(rd_req), .px_x(rd_x), .px_y(rd_y), .px_rgb(24'd0),
               .o_v(ri_v), .o_idx(ri_idx), .o_rgb(), .n_oob());
    generate if (CANVAS) begin : be_canvas
        // canvas in block RAM on the card, scanned out to the host (canvas.v): line rate for any pixel order
        wire         ai_v, bq_v, bq_pop;
        wire [20:0]  ai_idx, bq_idx;
        wire [23:0]  ai_rgb, bq_rgb;
        wire [2:0]   unused_bc;
        px_idx pa (.clk(rclk), .clr(pclr), .en(1'b1), .width(width), .height(height), .px_v(a_v), .px_x(a_x), .px_y(a_y), .px_rgb(a_rgb),
                   .o_v(ai_v), .o_idx(ai_idx), .o_rgb(ai_rgb), .n_oob(c_aoob));
        px_in pb (.clk(tclk), .clr(pclr), .en(1'b1), .width(width), .height(height), .px_v(bpx_v), .px_x(bpx_x), .px_y(bpx_y), .px_rgb(bpx_rgb),
                  .rclk(rclk), .arst(link_down), .q_v(bq_v), .q_idx(bq_idx), .q_rgb(bq_rgb), .q_pop(bq_pop), .n_drop(c_bdrop), .n_oob(c_boob));
        canvas cv (.wclk(rclk), .pclr(pclr), .clear(canvas_clr), .a_v(ai_v), .a_idx(ai_idx), .a_rgb(ai_rgb),
                   .b_v(bq_v), .b_idx(bq_idx), .b_rgb(bq_rgb), .b_pop(bq_pop),
                   .sclk(tclk), .arst(xcvr_reset), .rb_req(ri_v && ri_idx < 21'd2073600), .rb_idx(ri_idx), .rb_v(rd_v), .rb_rgb(rd_rgb), .clk(coreclk), .on(fb_on), .tbl_lo(dma_lo), .tbl_hi(dma_hi), .tbl_set(dma_set[4:0]),
                   .m_address(m_address), .m_burstcount(m_burstcount), .m_writedata(m_writedata), .m_byteenable(m_byteenable),
                   .m_write(m_write), .m_waitrequest(m_waitrequest), .n_pixels(c_pixels), .n_bursts(c_bursts), .n_frames(n_frames));
        assign c_adrop = 32'd0;
        assign fb_dbg = n_frames;
    end
    else begin : be_direct
        // every pixel is written to the host as it arrives (fbwr.v): exact colours, 27.8 M scattered pixels/s
        wire         aq_v, bq_v, aq_pop, bq_pop;
        wire [20:0]  aq_idx, bq_idx;
        wire [23:0]  aq_rgb, bq_rgb;
        wire [2:0]   bc;
        px_in pa (.clk(rclk), .clr(pclr), .en(fb_on), .width(width), .height(height), .px_v(a_v), .px_x(a_x), .px_y(a_y), .px_rgb(a_rgb),
                  .rclk(coreclk), .arst(link_down), .q_v(aq_v), .q_idx(aq_idx), .q_rgb(aq_rgb), .q_pop(aq_pop), .n_drop(c_adrop), .n_oob(c_aoob));
        px_in pb (.clk(tclk), .clr(pclr), .en(fb_on), .width(width), .height(height), .px_v(bpx_v), .px_x(bpx_x), .px_y(bpx_y), .px_rgb(bpx_rgb),
                  .rclk(coreclk), .arst(xcvr_reset), .q_v(bq_v), .q_idx(bq_idx), .q_rgb(bq_rgb), .q_pop(bq_pop), .n_drop(c_bdrop), .n_oob(c_boob));
        fbwr fb (.clk(coreclk), .clr(pclr), .a_v(aq_v), .b_v(bq_v), .a_idx(aq_idx), .b_idx(bq_idx), .a_rgb(aq_rgb), .b_rgb(bq_rgb), .a_pop(aq_pop), .b_pop(bq_pop),
                 .tbl_lo(dma_lo), .tbl_hi(dma_hi), .tbl_set(dma_set[4:0]),
                 .m_address(m_address), .m_burstcount(bc), .m_writedata(m_writedata), .m_byteenable(m_byteenable),
                 .m_write(m_write), .m_waitrequest(m_waitrequest), .n_bursts(c_bursts), .n_pixels(c_pixels), .dbg(fb_dbg));
        assign m_burstcount = {3'd0, bc};
        assign rd_v = ri_v;                             // no canvas to read: every pixel reads black
        assign rd_rgb = 24'd0;
        assign n_frames = 32'd0;
    end endgenerate
endmodule
