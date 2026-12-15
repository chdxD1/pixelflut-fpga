// SPDX-License-Identifier: MIT
// =====================================================================================================================
// pxgen.v - top level of the Pixelflut traffic generator: pixelflut-v6 and TCP text at 40G line rate on the QSFP port
// =====================================================================================================================
//
// The load source for a Pixelflut server on another card (or anything else at the far end of the QSFP link):
//
//   gen (pxgen_core) -> tx_mac -> pcs_tx -> QSFP tx
//   QSFP rx -> pcs_rx_lane x4 -> pcs_rx_align -> rx_mac      (counters only: link status, frames the server sends back)
//
// Traffic, pixel order and colours: gen.v. The receive side only shows that the link is up and counts what comes back
// (SYN+ACK and ACK frames of a TCP server); it is never looked at by the generator.
//
// Clock domains: txclk[0] (161 MHz) runs the generator and tx_mac, rxclk[0] the receive MAC, clk_u59 (100 MHz) the
// registers. Configuration registers are static while the generator runs and are used without synchronisers.
//
// Control: PCIe Gen3 x4 endpoint (1172:ca7a, subsystem 0021) with the Platform Designer system pxgen_sys (built from
// pxgen_sys.tcl, which holds the register map); host tool tools/pxgen.py. lctl / lstat as in pixelflut.v.
// =====================================================================================================================
module pxgen (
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
    wire [31:0] status = {16'd0, derr_cor_ext_rcv, derr_cor_ext_rpl, derr_rpl, dlup, ltssmstate, lane_act, currentspeed};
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
    wire [31:0]  freq [0:3], cnt_am [0:3], cnt_bad [0:3], cnt_blk [0:3];   // per lane: rx clock frequency, markers, bad headers, blocks
    wire [3:0]   blk;                                // block lock per lane
    wire         aligned;                            // all four lanes deskewed and reordered
    wire [7:0]   lanemap;                            // physical -> logical lane map (2 bits per lane)
    wire [31:0]  n_loss, n_amg, n_txg;
    wire [31:0]  rx_f, rx_crc, rx_ctrl, rx_short;    // rx_mac: frames, CRC errors, MAC control frames, runts
    wire [31:0]  tx_f, tx_pz, tx_dbg;                // tx_mac: frames, PAUSE frames sent, debug
    reg  [1:0]   sync_xrst = 2'b00;
    always @(posedge clk_u59) sync_xrst <= {sync_xrst[0], lctl[14]};
    wire         xcvr_reset = ~npor | sync_xrst[1];
    wire [31:0]  lstat = {modprsl, aligned, pll_cal_busy, pll_locked, txrdy, 4'd0, 4'd0, rxrdy, blk, ltd, ltr};
    wire         rclk, tclk;                         // receive-side / transmit-side clock (lane 0)
    assign       rclk = rxclk[0];
    assign       tclk = txclk[0];

    // ------------------------------------------------------------------
    // Generator configuration registers (see pxgen_sys.tcl)
    // ------------------------------------------------------------------
    wire [31:0]  gctl, dmac_lo, dmac_hi, smac_lo, smac_hi, sip4, dip4, ports, pfxa, pfxb, sip6a, sip6b, sip6c, sip6d,
                 origin, size, originb, nconn_r, gap_r, seed_r, isn_r;
    wire [31:0]  g_frames, g_pixels, g_passes, g_stall, g_cycles;
    wire [7:0]   g_epoch;
    wire         g_busy;

    // ------------------------------------------------------------------
    // Receive lanes: per-lane block sync, then lane alignment into
    // 4-block groups
    // ------------------------------------------------------------------
    wire [3:0]   lval, lam, llock;                   // per lane: block valid, block is an alignment marker, block lock
    wire [263:0] lblk;                               // the four 66-bit blocks
    wire [7:0]   lml;                                // lane number carried by each lane's marker (2 bits per lane)
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : lane
        pcs_rx_lane rl (.clk(rxclk[i]), .rxd(rxd[i][63:0]), .rxinv(lctl[28 + i]), .rxswap(lctl[26]), .clr(lctl[17]),
                        .bval(lval[i]), .blk(lblk[66*i +: 66]), .is_am(lam[i]), .am_lane(lml[2*i +: 2]), .lock(llock[i]),
                        .cnt_am(cnt_am[i]), .cnt_bad(cnt_bad[i]), .cnt_blk(cnt_blk[i]));
        reg [9:0]   fdiv = 10'd0;                    // rx clock / 1024, counted below in clk_u59 for the frequency readout
        always @(posedge rxclk[i]) fdiv <= fdiv + 10'd1;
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
    wire         fv, fsop, feop, ferr;               // rx_mac output (not used: frames are only counted)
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
    // The generator (gen.v)
    // ------------------------------------------------------------------
    // aligned (rx clock) and the transceiver reset (register clock) reach the generator's tx clock through a synchroniser
    reg  [1:0]   sync_ld = 2'b11;
    always @(posedge tclk) sync_ld <= {sync_ld[0], !aligned || xcvr_reset};
    wire         link_down = sync_ld[1];
    wire         mv, msop, meop, merr, mrdy;         // frames to tx_mac
    wire [5:0]   mlb;
    wire [255:0] md;
    assign       merr = 1'b0;
    pxgen_core #(.NCONN(64)) g (
        .clk(tclk), .link_down(link_down),
        .run(gctl[0]), .syn_tog(gctl[4]), .clr_tog(gctl[8]), .mode_tcp(gctl[1]), .order_col(gctl[2]), .cont(gctl[3]),
        .dmac({dmac_hi[15:0], dmac_lo}), .smac({smac_hi[15:0], smac_lo}), .sip4(sip4), .dip4(dip4),
        .sport0(ports[31:16]), .dport(ports[15:0]), .pfx({pfxa, pfxb}), .sip6({sip6a, sip6b, sip6c, sip6d}),
        .x0(origin[15:0]), .y0(origin[31:16]), .w(size[15:0]), .h(size[31:16]), .x0b(originb[15:0]), .y0b(originb[31:16]),
        .nconn(nconn_r[7:0]), .gap(gap_r[15:0]), .seed(seed_r[23:0]), .isn(isn_r),
        .ov(mv), .osop(msop), .oeop(meop), .olb(mlb), .od(md), .ordy(mrdy),
        .epoch_o(g_epoch), .busy(g_busy), .n_frames(g_frames), .n_pixels(g_pixels), .n_passes(g_passes), .n_stall(g_stall), .n_cycles(g_cycles));

    // ------------------------------------------------------------------
    // Transmit MAC and PCS (tclk)
    // ------------------------------------------------------------------
    // Transmit MAC: preamble, FCS, PCS blocks; honours received PAUSE via hold_req, never sends PAUSE itself.
    // quantum_cycles = 2: one pause quantum (512 bit times) is 2 cycles at 4 lanes x 64 bits per cycle.
    wire         sv;                                 // transmit group (tx_mac -> pcs_tx)
    wire [263:0] sd;
    wire         sp;
    tx_mac txm (.clk(tclk), .iv(mv), .isop(msop), .ieop(meop), .ierr(merr), .ilb(mlb), .id(md), .irdy(mrdy),
                .pause_req(1'b0), .pause_quanta(16'd0), .src_mac({smac_hi[15:0], smac_lo}),
                .hold_req(hold_req), .hold_quanta(rxpz_hold), .quantum_cycles(4'd2),
                .gv(sv), .gd(sd), .gpop(sp), .clr(lctl[17]), .n_frames(tx_f), .n_pause(tx_pz), .dbg(tx_dbg));
    pcs_tx tx (.clk(tclk), .no_am(lctl[16]), .txinv(lctl[3:0]), .src_valid(sv), .src_data(sd), .src_pop(sp),
               .txd0(txd[0]), .txd1(txd[1]), .txd2(txd[2]), .txd3(txd[3]), .n_groups(n_txg));

    // LEDs: heartbeat, alignment, block lock, lock-to-data, PLL lock, generator busy, mode, link down
    assign leds = {hb[26], aligned, &blk, &ltd, pll_locked, g_busy, gctl[1], gctl[0], link_down};

    // ------------------------------------------------------------------
    // Platform Designer system: PCIe endpoint (registers, TXS port),
    // I2C masters, temperature sensor, transceiver PLL,
    // reset controller and the 4-lane PHY
    // ------------------------------------------------------------------
    pxgen_sys u_sys (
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
        // the TXS slave of the hard IP is not used
        .coreclk_clk (),
        .txs_address (64'd0), .txs_chipselect (1'b0), .txs_byteenable (16'd0), .txs_readdata (), .txs_writedata (128'd0),
        .txs_read (1'b0), .txs_write (1'b0), .txs_burstcount (6'd0), .txs_readdatavalid (), .txs_waitrequest (),
        // global registers
        .leds_export (leds_pio), .magic_export (32'hCA7A0001), .uptime_export (uptime), .scratch_export (scratch_unused), .status_export (status),
        .temp_export (temp_word),
        // generator configuration and counters
        .gctl_export (gctl), .dmaclo_export (dmac_lo), .dmachi_export (dmac_hi), .smaclo_export (smac_lo), .smachi_export (smac_hi),
        .sip4_export (sip4), .dip4_export (dip4), .ports_export (ports), .pfxa_export (pfxa), .pfxb_export (pfxb),
        .sip6a_export (sip6a), .sip6b_export (sip6b), .sip6c_export (sip6c), .sip6d_export (sip6d),
        .origin_export (origin), .size_export (size), .originb_export (originb), .nconn_export (nconn_r), .gap_export (gap_r),
        .seed_export (seed_r), .isn_export (isn_r),
        .gframes_export (g_frames), .gpixels_export (g_pixels), .gpasses_export (g_passes), .gstall_export (g_stall),
        .gcycles_export (g_cycles), .gstat_export ({g_busy, 23'd0, g_epoch}),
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
        .qfin_export (32'd0), .qfdrop_export (32'd0), .qflvl_export (32'd0), .qfout_export (32'd0), .qtxf_export (tx_f), .qtxpz_export (tx_pz), .qtxg_export (n_txg),
        .qtxdbg_export (tx_dbg),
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
