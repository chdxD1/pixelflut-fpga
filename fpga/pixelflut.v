// SPDX-License-Identifier: MIT
// =====================================================================================================================
// pixelflut.v - top level of the Pixelflut server
// =====================================================================================================================
//
// A Pixelflut server on the QSFP port: every pixel that arrives is written into a canvas in block RAM (canvas.v),
// and the canvas is copied over and over through the PCIe link into a framebuffer in host memory (8 MiB in eight
// 1 MiB DMA chunks), where the pxfpga driver presents it as a V4L2 capture device. With CANVAS = 0 the pixels are
// written to the host directly instead (fbwr.v). The ConnectX-4 Lx lanes are not used.
//
//   QSFP rx -> pcs_rx_lane x4 -> pcs_rx_align -> rx_mac -+-> pxrx --pixels------------------------+
//                                                        |     \--reply requests--> pxtx -+       +-> canvas -> hip.txs
//                                                        +-> [TCP to my MAC] fw_fifo      |       |   (PCIe writes)
//                                                                  -> tcpeng --pixels-----|-------+
//                                                                        \--> fw_fifo ----+-> fw_arb -> tx_mac -> pcs_tx -> QSFP tx
//
// Protocols (details in the module headers):
//   pixelflut-v6   pxrx     any IPv6 packet into the configured prefix: x, y, r, g, b in the destination address
//   pingxelflut    pxrx     ICMPv6 echo request to the card's address with the pixel in the payload
//   ARP, NDP       pxrx + pxtx   the card answers for its IPv4 address, its IPv6 address and (on-link mode) the whole
//                                pixel prefix; in routed mode the prefix is routed to the card's address instead
//   Pixelflut TCP  tcpeng   the classic ASCII protocol (PX / SIZE / HELP) over IPv4 and IPv6
//
// Clock domains: rxclk[0] (lane 0 recovered clock, 161 MHz) runs rx_mac and pxrx, txclk[0] the TCP engine, the reply
// builder, the canvas scan and tx_mac, coreclk (PCIe application clock, 250 MHz) the PCIe write master, clk_u59 (100 MHz) the
// registers and housekeeping. Configuration registers are static while traffic runs and are used without
// synchronisers; pixels and frames cross in dual-clock FIFOs.
//
// Control: PCIe Gen3 x4 endpoint (1172:ca7a, subsystem 0020) with the Platform Designer system pixelflut_sys (built
// from pixelflut_sys.tcl, which holds the register map); host tool tools/pixelflut.py.
//
//   lctl (link control)                              pxctl (0x500)
//     [3:0]   TX lane polarity invert                  [0] ARP/ND responder       [3] TCP engine
//     [7:4]   rx_set_locktoref per lane                [1] pixelflut-v6           [4] framebuffer writer
//     [11:8]  rx_set_locktodata per lane               [2] pingxelflut            [5] pixels only inside the prefix
//     [12]    capture arm (toggle)                     [8] clear the pixelflut counters (toggle)  [9] clear the canvas (toggle)
//     [13]    capture all (also invalid blocks)            [6] NDP for the whole pixel prefix (on-link mode)
//     [14]    transceiver reset
//     [16]    TX without alignment markers
//     [17]    clear link counters (toggle)
//     [21:18] serial loopback per lane
//     [22]    capture: wait for an alignment marker
//     [26]    swap the two 32-bit halves of rx data
//     [31:28] RX lane polarity invert
//
//   lstat = {modprsl, aligned, pll_cal_busy, pll_locked, txrdy[3:0], cap_done[3:0], 4'd0, rxrdy[3:0],
//            block lock[3:0], lockedtodata[3:0], lockedtoref[3:0]}
// =====================================================================================================================
module pixelflut (
    input  wire       clk_u59,          // 100 MHz housekeeping clock
    input  wire       clk_pcie1,        // PCIe reference clock
    input  wire       pcie1_perstn,     // PCIe fundamental reset (active low)
    input  wire [3:0] pcie1_rx,
    output wire [3:0] pcie1_tx,
    input  wire       clk_y5,           // 644.53125 MHz transceiver reference, QSFP side
    input  wire [3:0] qsfp_rx,
    output wire [3:0] qsfp_tx,
    inout  wire       sda_ch1,          // I2C bus 1: QSFP cage, retimer (open drain)
    inout  wire       scl_ch1,
    inout  wire       sda_ch2,          // I2C bus 2: board sensors
    inout  wire       scl_ch2,
    input  wire       modprsl,          // QSFP module present (active low)
    output wire [8:0] leds
);
    // ------------------------------------------------------------------
    // Housekeeping: PCIe status word, uptime,
    // heartbeat, power-on reset, I2C open-drain drivers, die temperature
    // ------------------------------------------------------------------
    wire [8:0]  leds_pio;
    wire [31:0] scratch_unused;
    wire [1:0]  currentspeed;
    wire [3:0]  lane_act;
    wire [4:0]  ltssmstate;
    wire        dlup, derr_rpl, derr_cor_ext_rpl, derr_cor_ext_rcv;
    localparam  CANVAS = 1;             // back end: 1 = canvas on the card + scan-out (canvas.v), 0 = direct writes (fbwr.v)
    wire [31:0] status = {CANVAS[0], 16'd0, derr_cor_ext_rcv, derr_cor_ext_rpl, derr_rpl, dlup, ltssmstate, lane_act, currentspeed};
    reg  [31:0] uptime  = 32'd0;        // seconds since configuration
    reg  [26:0] prescale = 27'd0;       // 100 MHz -> 1 Hz
    reg         sec_tick = 1'b0;        // one-cycle pulse per second (frequency counters below)
    reg  [26:0] hb = 27'd0;             // heartbeat counter for the LED
    reg  [19:0] por_cnt = 20'd0;        // power-on reset: npor released after 2^19 cycles (~5 ms)
    wire        npor = por_cnt[19];
    always @(posedge clk_u59) if (!por_cnt[19]) por_cnt <= por_cnt + 20'd1;
    always @(posedge clk_u59) begin
        hb <= hb + 27'd1;
        sec_tick <= (prescale == 27'd99_999_999);
        if (prescale == 27'd99_999_999) begin
            prescale <= 27'd0;
            uptime <= uptime + 32'd1;
        end else begin
            prescale <= prescale + 27'd1;
        end
    end
    // I2C: the masters in pixelflut_sys drive "output enable" only; the pin is pulled low or left floating
    wire sda1_oe, scl1_oe, sda2_oe, scl2_oe;
    assign sda_ch1 = sda1_oe ? 1'b0 : 1'bz;
    assign scl_ch1 = scl1_oe ? 1'b0 : 1'bz;
    assign sda_ch2 = sda2_oe ? 1'b0 : 1'bz;
    assign scl_ch2 = scl2_oe ? 1'b0 : 1'bz;
    // temperature sensing diode: latch the reading on every end-of-conversion edge, count conversions
    wire        tsd_eoc;
    wire [9:0]  tsd_tempout;
    reg  [2:0]  eoc_sync = 3'b000;
    reg  [9:0]  temp_q   = 10'd0;
    reg  [15:0] eoc_cnt  = 16'd0;
    always @(posedge clk_u59) begin
        eoc_sync <= {eoc_sync[1:0], tsd_eoc};
        if (eoc_sync[1] & ~eoc_sync[2]) begin
            temp_q <= tsd_tempout;
            eoc_cnt <= eoc_cnt + 16'd1;
        end
    end
    wire [31:0] temp_word = {eoc_cnt, 6'd0, temp_q};

    // ------------------------------------------------------------------
    // Link signals (QSFP lanes)
    // ------------------------------------------------------------------
    wire [31:0]  lctl;                               // link control register (bits: see header)
    wire [3:0]   ltr, ltd, rxrdy, txrdy, dvalid, arst, drst, tarst, tdrst, rx_calbusy, tx_calbusy;
    wire         pll_locked, pll_cal_busy, pll_powerdown;
    wire [3:0]   rxclk, txclk;                       // per-lane recovered / transmit clocks
    wire [127:0] rxd [0:3];                          // PHY parallel data (64 bits used per lane)
    wire [19:0]  rxc [0:3];
    wire [63:0]  txd [0:3];
    wire [3:0]   cap_done;                           // lane capture RAMs (debug: raw 66-bit blocks per lane, 1024 entries)
    wire [31:0]  freq [0:3], cnt_am [0:3], cnt_bad [0:3], cnt_blk [0:3];   // per lane: rx clock frequency, markers, bad headers, blocks
    wire [9:0]   cap_addr [0:3];
    wire [127:0] cap_data [0:3];
    wire [3:0]   cap_wr;
    wire [3:0]   blk;                                // block lock per lane
    wire         aligned;                            // all four lanes deskewed and reordered
    wire [7:0]   lanemap;                            // physical -> logical lane map (2 bits per lane)
    wire [31:0]  n_loss, n_amg, n_txg;
    wire [31:0]  rx_f, rx_crc, rx_ctrl, rx_short;    // rx_mac: frames, CRC errors, MAC control frames, runts
    wire [31:0]  tx_f, tx_pz, tx_dbg;                // tx_mac: frames, PAUSE frames sent, debug
    reg  [1:0]   sync_xrst = 2'b00;
    always @(posedge clk_u59) sync_xrst <= {sync_xrst[0], lctl[14]};
    wire         xcvr_reset = ~npor | sync_xrst[1];
    wire [31:0]  lstat = {modprsl, aligned, pll_cal_busy, pll_locked, txrdy, cap_done, 4'd0, rxrdy, blk, ltd, ltr};
    wire         rclk, tclk;                         // receive-side / transmit-side clock (lane 0)
    assign       rclk = rxclk[0];
    assign       tclk = txclk[0];
    wire         coreclk;                            // PCIe application clock

    // ------------------------------------------------------------------
    // Configuration registers
    // ------------------------------------------------------------------
    wire [31:0]  pxctl, mac_lo, mac_hi, ip4, width_r, height_r, port_r, plen_r, ip6a, ip6b, ip6c, ip6d, pfxa, pfxb, pfxc, pfxd, dma_lo, dma_hi, dma_set, tgen;
    wire [47:0]  my_mac = {mac_hi[15:0], mac_lo};
    wire [127:0] my_ip6 = {ip6a, ip6b, ip6c, ip6d};
    wire [127:0] px_prefix = {pfxa, pfxb, pfxc, pfxd};
    wire [15:0]  width = width_r[15:0], height = height_r[15:0];
    wire         resp_en = pxctl[0], v6_en = pxctl[1], ping_en = pxctl[2], tcp_en = pxctl[3], fb_en = pxctl[4], prefix_chk = pxctl[5], ndp_pfx = pxctl[6];
    wire         pclr = pxctl[8];

    // ------------------------------------------------------------------
    // Receive lanes: per-lane block sync + capture RAM, then lane
    // alignment into 4-block groups
    // ------------------------------------------------------------------
    wire [3:0]   lval, lam, llock;                   // per lane: block valid, block is an alignment marker, block lock
    wire [263:0] lblk;                               // the four 66-bit blocks
    wire [7:0]   lml;                                // lane number carried by each lane's marker (2 bits per lane)
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : lane
        pcs_rx_lane rl (.clk(rxclk[i]), .rxd(rxd[i][63:0]), .rxinv(lctl[28 + i]), .rxswap(lctl[26]), .clr(lctl[17]),
                        .bval(lval[i]), .blk(lblk[66*i +: 66]), .is_am(lam[i]), .am_lane(lml[2*i +: 2]), .lock(llock[i]),
                        .cnt_am(cnt_am[i]), .cnt_bad(cnt_bad[i]), .cnt_blk(cnt_blk[i]));
        // Lane capture (debug): on an arm toggle (lctl[12]) record 1024 blocks into the lane's capture RAM, either at
        // once or - with lctl[22] - starting at the next alignment marker; lctl[13] also records invalid blocks.
        // Entry: {52'd0, 2'b00, marker lane, is_am, valid, lock, block[65:0]}
        reg [2:0]   sync_arm = 3'd0;
        reg [1:0]   sync_trig = 2'd0, sync_capall = 2'd0;
        reg         capturing = 1'b0, waiting = 1'b0, done = 1'b0, wr = 1'b0;
        reg [9:0]   waddr = 10'd0, wa_q = 10'd0;
        reg [127:0] wdata = 128'd0;
        reg [9:0]   fdiv = 10'd0;                    // rx clock / 1024, counted below in clk_u59 for the frequency readout
        always @(posedge rxclk[i]) begin
            sync_arm <= {sync_arm[1:0], lctl[12]};
            sync_trig <= {sync_trig[0], lctl[22]};
            sync_capall <= {sync_capall[0], lctl[13]};
            fdiv <= fdiv + 10'd1;
            wr <= 1'b0;
            if (sync_arm[1] ^ sync_arm[2]) begin
                capturing <= !sync_trig[1];
                waiting <= sync_trig[1];
                waddr <= 10'd0;
                done <= 1'b0;
            end else begin
                if (waiting && lam[i]) begin
                    waiting <= 1'b0;
                    capturing <= 1'b1;
                end
                if ((capturing || (waiting && lam[i])) && (lval[i] || sync_capall[1])) begin
                    wr <= 1'b1;
                    wa_q <= waddr;
                    waddr <= waddr + 10'd1;
                    wdata <= {52'd0, 2'b00, lml[2*i +: 2], lam[i], lval[i], llock[i], lblk[66*i +: 66]};
                    if (&waddr) begin
                        capturing <= 1'b0;
                        done <= 1'b1;
                    end
                end
            end
        end
        assign cap_wr[i] = wr;
        assign cap_addr[i] = wa_q;
        assign cap_data[i] = wdata;
        assign cap_done[i] = done;
        // recovered-clock frequency: count fdiv[9] edges per second (x1024 = Hz)
        reg [2:0]  sync_f = 3'd0;
        reg [21:0] fcnt = 22'd0;
        reg [31:0] fval = 32'd0;
        always @(posedge clk_u59) begin
            sync_f <= {sync_f[1:0], fdiv[9]};
            if (sec_tick) begin
                fval <= {fcnt, 10'd0};
                fcnt <= 22'd0;
            end else if (sync_f[1] & ~sync_f[2]) begin
                fcnt <= fcnt + 22'd1;
            end
        end
        assign freq[i] = fval;
    end endgenerate
    assign blk = llock;
    wire         gv;                                 // aligned receive group
    wire [263:0] gd;
    pcs_rx_align al (.clk(rclk), .lclk(rxclk), .lval(lval), .lblk(lblk), .lam(lam), .lamlane(lml), .llock(llock), .clr(lctl[17]),
                     .gvalid(gv), .gdata(gd), .aligned(aligned), .lanemap(lanemap), .n_align_loss(n_loss), .n_amgroups(n_amg));

    // ------------------------------------------------------------------
    // Receive MAC (rclk)
    // ------------------------------------------------------------------
    wire         fv, fsop, feop, ferr;               // rx_mac output
    wire [5:0]   flb;
    wire [255:0] fd;
    wire         rxpz_v;                             // received PAUSE
    wire [15:0]  rxpz_q;
    rx_mac rxm (.clk(rclk), .gvalid(gv), .gdata(gd), .clr(lctl[17]), .fv(fv), .fd(fd), .fsop(fsop), .feop(feop), .ferr(ferr), .flb(flb),
                .n_frames(rx_f), .n_crc_err(rx_crc), .n_ctrl(rx_ctrl), .n_short(rx_short), .pz_valid(rxpz_v), .pz_quanta(rxpz_q));
    // A received PAUSE frame (rx clock) must stop the transmitter (tx clock): toggle + quanta register.
    // The quanta register is written with the toggle and read two cycles later in the other domain, so it is stable.
    reg          rxpz_tog = 1'b0;
    reg  [15:0]  rxpz_hold = 16'd0;
    always @(posedge rclk) if (rxpz_v) begin
        rxpz_tog <= ~rxpz_tog;
        rxpz_hold <= rxpz_q;
    end
    reg  [2:0]   sync_pz = 3'b000;
    always @(posedge tclk) sync_pz <= {sync_pz[1:0], rxpz_tog};
    wire         hold_req = sync_pz[1] ^ sync_pz[2];

    // ------------------------------------------------------------------
    // The Pixelflut datapath (pxcore.v): classifier, reply builder, TCP
    // engine, framebuffer writer
    // ------------------------------------------------------------------
    wire         link_down = !aligned || xcvr_reset; // FIFOs written in rclk are held in reset until the lanes are aligned
    wire         mv, msop, meop, merr, mrdy;         // frames to tx_mac
    wire [5:0]   mlb;
    wire [255:0] md;
    wire [63:0]  txs_address;                        // PCIe writes into the host framebuffer
    wire [5:0]   txs_burstcount;
    wire [127:0] txs_writedata;
    wire [15:0]  txs_byteenable;
    wire         txs_write, txs_waitrequest;
    wire [31:0]  c_v6, c_ping, c_arp, c_nd, c_rxv6, c_rxoth, c_txrep, c_rqdrop, tr_in, tr_drop, tr_lvl, tr_out, c_syn, c_tpx, c_tbytes, tt_in, tt_drop,
                 c_adrop, c_aoob, c_bdrop, c_boob, c_bursts, c_pixels, fb_dbg;
    pxcore #(.NCONN(32), .CANVAS(CANVAS)) core (
        .rclk(rclk), .tclk(tclk), .coreclk(coreclk), .link_down(link_down), .xcvr_reset(xcvr_reset), .lclr(lctl[17]), .pclr(pclr), .canvas_clr(pxctl[9]),
        .my_mac(my_mac), .ip4(ip4), .my_ip6(my_ip6), .px_prefix(px_prefix), .plen_r(plen_r), .port_r(port_r), .width(width), .height(height),
        .resp_en(resp_en), .v6_en(v6_en), .ping_en(ping_en), .tcp_en(tcp_en), .fb_en(fb_en), .prefix_chk(prefix_chk), .ndp_pfx(ndp_pfx),
        .dma_lo(dma_lo), .dma_hi(dma_hi), .dma_set(dma_set), .tgen(tgen),
        .fv(fv), .fsop(fsop), .feop(feop), .ferr(ferr), .flb(flb), .fd(fd),
        .mv(mv), .msop(msop), .meop(meop), .merr(merr), .mlb(mlb), .md(md), .mrdy(mrdy),
        .m_address(txs_address), .m_burstcount(txs_burstcount), .m_writedata(txs_writedata), .m_byteenable(txs_byteenable),
        .m_write(txs_write), .m_waitrequest(txs_waitrequest),
        .c_v6(c_v6), .c_ping(c_ping), .c_arp(c_arp), .c_nd(c_nd), .c_rxv6(c_rxv6), .c_rxoth(c_rxoth), .c_txrep(c_txrep), .c_rqdrop(c_rqdrop),
        .tr_in(tr_in), .tr_drop(tr_drop), .tr_lvl(tr_lvl), .tr_out(tr_out), .c_syn(c_syn), .c_tpx(c_tpx), .c_tbytes(c_tbytes), .tt_in(tt_in), .tt_drop(tt_drop),
        .c_adrop(c_adrop), .c_aoob(c_aoob), .c_bdrop(c_bdrop), .c_boob(c_boob), .c_bursts(c_bursts), .c_pixels(c_pixels), .fb_dbg(fb_dbg));

    // ------------------------------------------------------------------
    // Transmit MAC and PCS (tclk)
    // ------------------------------------------------------------------
    // Transmit MAC: preamble, FCS, PCS blocks; honours received PAUSE via hold_req, never sends PAUSE itself.
    // quantum_cycles = 2: one pause quantum (512 bit times) is 2 cycles at 4 lanes x 64 bits per cycle.
    wire         sv;                                 // transmit group (tx_mac -> pcs_tx)
    wire [263:0] sd;
    wire         sp;
    tx_mac txm (.clk(tclk), .iv(mv), .isop(msop), .ieop(meop), .ierr(merr), .ilb(mlb), .id(md), .irdy(mrdy),
                .pause_req(1'b0), .pause_quanta(16'd0), .src_mac(my_mac),
                .hold_req(hold_req), .hold_quanta(rxpz_hold), .quantum_cycles(4'd2),
                .gv(sv), .gd(sd), .gpop(sp), .clr(lctl[17]), .n_frames(tx_f), .n_pause(tx_pz), .dbg(tx_dbg));
    pcs_tx tx (.clk(tclk), .no_am(lctl[16]), .txinv(lctl[3:0]), .src_valid(sv), .src_data(sd), .src_pop(sp),
               .txd0(txd[0]), .txd1(txd[1]), .txd2(txd[2]), .txd3(txd[3]), .n_groups(n_txg));

    // LEDs: heartbeat, alignment, block lock, lock-to-data, PLL lock, enables
    assign leds = {hb[26], aligned, &blk, &ltd, pll_locked, fb_en, tcp_en, v6_en, resp_en};

    // ------------------------------------------------------------------
    // Platform Designer system: PCIe endpoint (registers, TXS port),
    // capture RAMs, I2C masters, temperature sensor, transceiver PLL,
    // reset controller and the 4-lane PHY
    // ------------------------------------------------------------------
    pixelflut_sys u_sys (
        .pcie_refclk_clk      (clk_pcie1),
        .slow_clk_clk         (clk_u59), .slow_reset_reset_n (npor),
        .pcie_npor_npor       (npor),
        .pcie_npor_pin_perst  (pcie1_perstn),
        .pcie_serial_rx_in0   (pcie1_rx[0]), .pcie_serial_rx_in1 (pcie1_rx[1]),
        .pcie_serial_rx_in2   (pcie1_rx[2]), .pcie_serial_rx_in3 (pcie1_rx[3]),
        .pcie_serial_tx_out0  (pcie1_tx[0]), .pcie_serial_tx_out1 (pcie1_tx[1]),
        .pcie_serial_tx_out2  (pcie1_tx[2]), .pcie_serial_tx_out3 (pcie1_tx[3]),
        .pcie_ctrl_test_in    (32'h0000_0000),
        .pcie_ctrl_simu_mode_pipe (1'b0),
        .pcie_speed_currentspeed     (currentspeed),
        .pcie_status_lane_act        (lane_act),
        .pcie_status_ltssmstate      (ltssmstate),
        .pcie_status_dlup            (dlup),
        .pcie_status_derr_rpl        (derr_rpl),
        .pcie_status_derr_cor_ext_rpl(derr_cor_ext_rpl),
        .pcie_status_derr_cor_ext_rcv(derr_cor_ext_rcv),
        // framebuffer writer: application clock and the TXS slave (write only)
        .coreclk_clk (coreclk),
        .txs_address (txs_address), .txs_chipselect (1'b1), .txs_byteenable (txs_byteenable), .txs_readdata (), .txs_writedata (txs_writedata),
        .txs_read (1'b0), .txs_write (txs_write), .txs_burstcount (txs_burstcount), .txs_readdatavalid (), .txs_waitrequest (txs_waitrequest),
        // global registers
        .leds_export (leds_pio), .magic_export (32'hCA7A0001), .uptime_export (uptime), .scratch_export (scratch_unused), .status_export (status),
        .temp_export (temp_word),
        // pixelflut configuration and counters
        .pxctl_export (pxctl), .maclo_export (mac_lo), .machi_export (mac_hi), .ip4_export (ip4), .width_export (width_r), .height_export (height_r),
        .port_export (port_r), .plen_export (plen_r), .ip6a_export (ip6a), .ip6b_export (ip6b), .ip6c_export (ip6c), .ip6d_export (ip6d),
        .pfxa_export (pfxa), .pfxb_export (pfxb), .pfxc_export (pfxc), .pfxd_export (pfxd),
        .dmalo_export (dma_lo), .dmahi_export (dma_hi), .dmaset_export (dma_set), .tgen_export (tgen),
        .pxv6_export (c_v6), .pxping_export (c_ping), .arp_export (c_arp), .nd_export (c_nd), .rxv6_export (c_rxv6), .rxoth_export (c_rxoth),
        .txrep_export (c_txrep), .rqdrop_export (c_rqdrop), .adrop_export (c_adrop), .bdrop_export (c_bdrop), .aoob_export (c_aoob), .boob_export (c_boob),
        .bursts_export (c_bursts), .pixels_export (c_pixels), .fbdbg_export (fb_dbg),
        .tcpsyn_export (c_syn), .tcppx_export (c_tpx), .tcpbytes_export (c_tbytes), .ttin_export (tt_in), .ttdrop_export (tt_drop),
        // I2C masters and temperature sensor
        .i2c1_sda_in (sda_ch1), .i2c1_scl_in (scl_ch1), .i2c1_sda_oe (sda1_oe), .i2c1_scl_oe (scl1_oe),
        .i2c_sda_in (sda_ch2), .i2c_scl_in (scl_ch2), .i2c_sda_oe (sda2_oe), .i2c_scl_oe (scl2_oe),
        .tsd_ctl_corectl (1'b1), .tsd_rst_reset (1'b0), .tsd_eoc_eoc (tsd_eoc), .tsd_temp_tempout (tsd_tempout),
        // QSFP link registers (link control/status, lane counters, MAC counters, TCP receive FIFO)
        .qlctl_export (lctl), .qlstat_export (lstat),
        .qfreq0_export (freq[0]), .qfreq1_export (freq[1]), .qfreq2_export (freq[2]), .qfreq3_export (freq[3]),
        .qam0_export (cnt_am[0]), .qam1_export (cnt_am[1]), .qam2_export (cnt_am[2]), .qam3_export (cnt_am[3]),
        .qbad0_export (cnt_bad[0]), .qbad1_export (cnt_bad[1]), .qbad2_export (cnt_bad[2]), .qbad3_export (cnt_bad[3]),
        .qblk0_export (cnt_blk[0]), .qblk1_export (cnt_blk[1]), .qblk2_export (cnt_blk[2]), .qblk3_export (cnt_blk[3]),
        .qalign_export ({lanemap, n_loss[23:0]}), .qamg_export (n_amg),
        .qrxf_export (rx_f), .qrxcrc_export (rx_crc), .qrxctrl_export (rx_ctrl), .qrxshort_export (rx_short),
        .qfin_export (tr_in), .qfdrop_export (tr_drop), .qflvl_export (tr_lvl), .qfout_export (tr_out), .qtxf_export (tx_f), .qtxpz_export (tx_pz), .qtxg_export (n_txg),
        .qtxdbg_export (tx_dbg),
        // capture RAMs (one 1024 x 128 dual-port RAM per lane, written in the lane's clock)
        .capq0_clk2_clk (rxclk[0]), .capq0_reset2_reset (1'b0), .capq0_reset2_reset_req (1'b0), .capq0_s2_address (cap_addr[0]), .capq0_s2_chipselect (cap_wr[0]), .capq0_s2_clken (1'b1), .capq0_s2_write (cap_wr[0]), .capq0_s2_writedata (cap_data[0]), .capq0_s2_byteenable (16'hFFFF), .capq0_s2_readdata (),
        .capq1_clk2_clk (rxclk[1]), .capq1_reset2_reset (1'b0), .capq1_reset2_reset_req (1'b0), .capq1_s2_address (cap_addr[1]), .capq1_s2_chipselect (cap_wr[1]), .capq1_s2_clken (1'b1), .capq1_s2_write (cap_wr[1]), .capq1_s2_writedata (cap_data[1]), .capq1_s2_byteenable (16'hFFFF), .capq1_s2_readdata (),
        .capq2_clk2_clk (rxclk[2]), .capq2_reset2_reset (1'b0), .capq2_reset2_reset_req (1'b0), .capq2_s2_address (cap_addr[2]), .capq2_s2_chipselect (cap_wr[2]), .capq2_s2_clken (1'b1), .capq2_s2_write (cap_wr[2]), .capq2_s2_writedata (cap_data[2]), .capq2_s2_byteenable (16'hFFFF), .capq2_s2_readdata (),
        .capq3_clk2_clk (rxclk[3]), .capq3_reset2_reset (1'b0), .capq3_reset2_reset_req (1'b0), .capq3_s2_address (cap_addr[3]), .capq3_s2_chipselect (cap_wr[3]), .capq3_s2_clken (1'b1), .capq3_s2_write (cap_wr[3]), .capq3_s2_writedata (cap_data[3]), .capq3_s2_byteenable (16'hFFFF), .capq3_s2_readdata (),
        // transceiver PLL (ATX) and reset controller
        .pllq_pll_refclk0_clk (clk_y5), .pllq_pll_powerdown_pll_powerdown (pll_powerdown), .pllq_pll_locked_pll_locked (pll_locked), .pllq_pll_cal_busy_pll_cal_busy (pll_cal_busy),
        .rstq_clock_clk (clk_u59), .rstq_reset_reset (xcvr_reset), .rstq_pll_select_pll_select (4'd0),
        .rstq_pll_powerdown_pll_powerdown (pll_powerdown), .rstq_pll_locked_pll_locked (pll_locked), .rstq_pll_cal_busy_pll_cal_busy (pll_cal_busy),
        .rstq_rx_analogreset_rx_analogreset (arst), .rstq_rx_digitalreset_rx_digitalreset (drst), .rstq_rx_cal_busy_rx_cal_busy (rx_calbusy),
        .rstq_rx_is_lockedtodata_rx_is_lockedtodata (ltd), .rstq_rx_ready_rx_ready (rxrdy),
        .rstq_tx_analogreset_tx_analogreset (tarst), .rstq_tx_digitalreset_tx_digitalreset (tdrst), .rstq_tx_cal_busy_tx_cal_busy (tx_calbusy), .rstq_tx_ready_tx_ready (txrdy),
        // The 4-lane native PHY. Per lane: serial data, recovered/transmit clocks (the TX core clock of every lane is
        // lane 0's), resets and calibration status from the reset controller, lock indications, 64-bit parallel data
        // in the low half of the 128-bit port, lock-to-ref/data and serial loopback from lctl.
        .phyq_rx_cdr_refclk0_clk (clk_y5),
        `define PHYPORTS(P, RXS, TXS) \
        .P``_rx_serial_data_ch0_rx_serial_data (RXS[0]), .P``_rx_serial_data_ch1_rx_serial_data (RXS[1]), .P``_rx_serial_data_ch2_rx_serial_data (RXS[2]), .P``_rx_serial_data_ch3_rx_serial_data (RXS[3]), \
        .P``_tx_serial_data_ch0_tx_serial_data (TXS[0]), .P``_tx_serial_data_ch1_tx_serial_data (TXS[1]), .P``_tx_serial_data_ch2_tx_serial_data (TXS[2]), .P``_tx_serial_data_ch3_tx_serial_data (TXS[3]), \
        .P``_rx_clkout_ch0_clk (rxclk[0]), .P``_rx_clkout_ch1_clk (rxclk[1]), .P``_rx_clkout_ch2_clk (rxclk[2]), .P``_rx_clkout_ch3_clk (rxclk[3]), \
        .P``_rx_coreclkin_ch0_clk (rxclk[0]), .P``_rx_coreclkin_ch1_clk (rxclk[1]), .P``_rx_coreclkin_ch2_clk (rxclk[2]), .P``_rx_coreclkin_ch3_clk (rxclk[3]), \
        .P``_tx_clkout_ch0_clk (txclk[0]), .P``_tx_clkout_ch1_clk (txclk[1]), .P``_tx_clkout_ch2_clk (txclk[2]), .P``_tx_clkout_ch3_clk (txclk[3]), \
        .P``_tx_coreclkin_ch0_clk (txclk[0]), .P``_tx_coreclkin_ch1_clk (txclk[0]), .P``_tx_coreclkin_ch2_clk (txclk[0]), .P``_tx_coreclkin_ch3_clk (txclk[0]), \
        .P``_rx_analogreset_ch0_rx_analogreset (arst[0]), .P``_rx_analogreset_ch1_rx_analogreset (arst[1]), .P``_rx_analogreset_ch2_rx_analogreset (arst[2]), .P``_rx_analogreset_ch3_rx_analogreset (arst[3]), \
        .P``_rx_digitalreset_ch0_rx_digitalreset (drst[0]), .P``_rx_digitalreset_ch1_rx_digitalreset (drst[1]), .P``_rx_digitalreset_ch2_rx_digitalreset (drst[2]), .P``_rx_digitalreset_ch3_rx_digitalreset (drst[3]), \
        .P``_tx_analogreset_ch0_tx_analogreset (tarst[0]), .P``_tx_analogreset_ch1_tx_analogreset (tarst[1]), .P``_tx_analogreset_ch2_tx_analogreset (tarst[2]), .P``_tx_analogreset_ch3_tx_analogreset (tarst[3]), \
        .P``_tx_digitalreset_ch0_tx_digitalreset (tdrst[0]), .P``_tx_digitalreset_ch1_tx_digitalreset (tdrst[1]), .P``_tx_digitalreset_ch2_tx_digitalreset (tdrst[2]), .P``_tx_digitalreset_ch3_tx_digitalreset (tdrst[3]), \
        .P``_rx_cal_busy_ch0_rx_cal_busy (rx_calbusy[0]), .P``_rx_cal_busy_ch1_rx_cal_busy (rx_calbusy[1]), .P``_rx_cal_busy_ch2_rx_cal_busy (rx_calbusy[2]), .P``_rx_cal_busy_ch3_rx_cal_busy (rx_calbusy[3]), \
        .P``_tx_cal_busy_ch0_tx_cal_busy (tx_calbusy[0]), .P``_tx_cal_busy_ch1_tx_cal_busy (tx_calbusy[1]), .P``_tx_cal_busy_ch2_tx_cal_busy (tx_calbusy[2]), .P``_tx_cal_busy_ch3_tx_cal_busy (tx_calbusy[3]), \
        .P``_rx_is_lockedtodata_ch0_rx_is_lockedtodata (ltd[0]), .P``_rx_is_lockedtodata_ch1_rx_is_lockedtodata (ltd[1]), .P``_rx_is_lockedtodata_ch2_rx_is_lockedtodata (ltd[2]), .P``_rx_is_lockedtodata_ch3_rx_is_lockedtodata (ltd[3]), \
        .P``_rx_is_lockedtoref_ch0_rx_is_lockedtoref (ltr[0]), .P``_rx_is_lockedtoref_ch1_rx_is_lockedtoref (ltr[1]), .P``_rx_is_lockedtoref_ch2_rx_is_lockedtoref (ltr[2]), .P``_rx_is_lockedtoref_ch3_rx_is_lockedtoref (ltr[3]), \
        .P``_rx_enh_data_valid_ch0_rx_enh_data_valid (dvalid[0]), .P``_rx_enh_data_valid_ch1_rx_enh_data_valid (dvalid[1]), .P``_rx_enh_data_valid_ch2_rx_enh_data_valid (dvalid[2]), .P``_rx_enh_data_valid_ch3_rx_enh_data_valid (dvalid[3]), \
        .P``_rx_parallel_data_ch0_rx_parallel_data (rxd[0]), .P``_rx_parallel_data_ch1_rx_parallel_data (rxd[1]), .P``_rx_parallel_data_ch2_rx_parallel_data (rxd[2]), .P``_rx_parallel_data_ch3_rx_parallel_data (rxd[3]), \
        .P``_rx_control_ch0_rx_control (rxc[0]), .P``_rx_control_ch1_rx_control (rxc[1]), .P``_rx_control_ch2_rx_control (rxc[2]), .P``_rx_control_ch3_rx_control (rxc[3]), \
        .P``_tx_parallel_data_ch0_tx_parallel_data ({64'd0, txd[0]}), .P``_tx_parallel_data_ch1_tx_parallel_data ({64'd0, txd[1]}), .P``_tx_parallel_data_ch2_tx_parallel_data ({64'd0, txd[2]}), .P``_tx_parallel_data_ch3_tx_parallel_data ({64'd0, txd[3]}), \
        .P``_tx_control_ch0_tx_control (18'd0), .P``_tx_control_ch1_tx_control (18'd0), .P``_tx_control_ch2_tx_control (18'd0), .P``_tx_control_ch3_tx_control (18'd0), \
        .P``_tx_enh_data_valid_ch0_tx_enh_data_valid (1'b1), .P``_tx_enh_data_valid_ch1_tx_enh_data_valid (1'b1), .P``_tx_enh_data_valid_ch2_tx_enh_data_valid (1'b1), .P``_tx_enh_data_valid_ch3_tx_enh_data_valid (1'b1), \
        .P``_rx_set_locktodata_ch0_rx_set_locktodata (lctl[8]), .P``_rx_set_locktodata_ch1_rx_set_locktodata (lctl[9]), .P``_rx_set_locktodata_ch2_rx_set_locktodata (lctl[10]), .P``_rx_set_locktodata_ch3_rx_set_locktodata (lctl[11]), \
        .P``_rx_set_locktoref_ch0_rx_set_locktoref (lctl[4]), .P``_rx_set_locktoref_ch1_rx_set_locktoref (lctl[5]), .P``_rx_set_locktoref_ch2_rx_set_locktoref (lctl[6]), .P``_rx_set_locktoref_ch3_rx_set_locktoref (lctl[7]), \
        .P``_rx_seriallpbken_ch0_rx_seriallpbken (lctl[18]), .P``_rx_seriallpbken_ch1_rx_seriallpbken (lctl[19]), .P``_rx_seriallpbken_ch2_rx_seriallpbken (lctl[20]), .P``_rx_seriallpbken_ch3_rx_seriallpbken (lctl[21])
        `PHYPORTS(phyq, qsfp_rx, qsfp_tx)
    );
endmodule
