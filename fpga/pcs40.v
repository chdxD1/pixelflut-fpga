// SPDX-License-Identifier: MIT
// =====================================================================================================================
// pcs40.v - soft 40GBASE-R PCS building blocks (IEEE 802.3 Clause 82: four lanes, 64b/66b, alignment markers)
//
// Used on the QSFP+ lanes of the Catapult card at 4 x 10.3125 Gb/s (plain 40GBASE-R).
// The transceivers run in PMA-direct mode and hand over / take 64 bits per lane per clock; everything from the
// 66:64 gearbox upwards is in soft logic here. Position in the datapath:
//   PHY words -> pcs_rx_lane (x4, one per recovered lane clock) -> pcs_rx_align -> groups -> rx_mac (mac40.v)
//   tx_mac (mac40.v) -> groups -> pcs_tx -> PHY words (x4)
//
// Conventions shared by all modules in this file and by mac40.v
//   block   {h[1:0], pl[63:0]}: a 66-bit 64b/66b block. h = {first, second} sync-header bit on the wire,
//           2'b10 = control block (block type byte in pl[7:0]), 2'b01 = data block. pl bit 0 is transmitted first.
//   group   four blocks of the same transmit/receive cycle, logical lane 0 in bits [65:0] .. lane 3 in [263:198].
//           The 256 payload bits of a group are scrambled / descrambled as one stream (lane 0 first, bit 0 first),
//           i.e. the scrambler sees the bits in wire order of the round-robin lane distribution.
//   markers one alignment-marker block per lane every 16384 blocks (Clause 82.2.7); the marker payload is
//           {~BIP, ~M2 ~M1 ~M0, BIP, M2 M1 M0} with the per-lane constants M0..M2 of Table 82-2 and the BIP-8 of
//           the blocks since the previous marker. Markers replace one group (no data is lost: the gearbox pacing
//           leaves room for them).
// Block type bytes seen here: 0x78 start (S, preamble follows), 0x1E idle, 0x87 .. 0xFF terminate with 0..7 data
// bytes (T0 .. T7; the full table is in mac40.v).
// Counters are cleared by a toggle on `clr` (the host writes a bit; every module synchronises and edge-detects it).
// =====================================================================================================================

// ---------------------------------------------------------------------------------------------------------------------
// pcs_tx - transmit PCS
//
//   group source -> [A] pacing + marker schedule -> [B] scrambler -> [C] marker insertion + per-lane 66:64 gearbox
//
// The four lanes share one clock (tx_clkout of channel 0). Each lane's gearbox receives one 66-bit block per
// cycle while it has fewer than 64 bits buffered, and emits 64 bits every cycle; every 33 cycles the buffers are
// full enough that no new block is needed (gcnt reaches 64), which is exactly the 66/64 rate difference. The
// source is popped only in cycles that need a block and are not marker cycles; otherwise idles are inserted.
// Three register stages keep the FIFO read, the 256-bit scrambler chain and the gearbox barrel shift apart.
// ---------------------------------------------------------------------------------------------------------------------
module pcs_tx (
    input  wire         clk,            // tx_clkout of channel 0 (all four channels run from the same PLL)
    input  wire         no_am,          // debug: suppress alignment markers (a plain 10G PCS partner needs none)
    input  wire [3:0]   txinv,          // per-lane polarity inversion of the serial data
    input  wire         src_valid,      // a group is available in src_data
    input  wire [263:0] src_data,       // the group (4 blocks, logical lane order)
    output wire         src_pop,        // the group in src_data is consumed this cycle
    output wire [63:0]  txd0, txd1, txd2, txd3,   // 64 bits per lane for the PHY (tx_parallel_data)
    output wire [31:0]  n_groups        // groups taken from the source
);
    // ------------------------------------------------------------------
    // Stage A: pacing, marker schedule, source select
    // ------------------------------------------------------------------
    // gcnt = bits buffered in the gearboxes (all lanes stay in step). While it is below 64 a new block is needed
    // (gcnt += 66 - 64 = 2 per block); once it reaches 64 the gearbox has a complete word of its own and this
    // cycle emits without a new block (gcnt -= 64).
    reg  [7:0]  gcnt = 8'd0;
    wire        need = (gcnt < 8'd64);
    // amcnt counts blocks per lane; every 16384th block (amcnt wrapped to 0) is the alignment marker.
    reg  [13:0] amcnt = 14'd0;
    wire        am_now = (amcnt == 14'd0) && !no_am;
    wire        take = need && !am_now && src_valid;
    assign src_pop = take;
    wire [263:0] idle = {4{2'b10, 64'h0000_0000_0000_001E}};     // four idle control blocks (type 0x1E)
    reg          vA = 1'b0, amA = 1'b0;                          // A: a block is produced this cycle / it is a marker
    reg  [7:0]   gcntA = 8'd0;
    reg  [263:0] grpA = {4{2'b10, 64'h0000_0000_0000_001E}};
    reg  [31:0]  ngrp = 32'd0;
    always @(posedge clk) begin
        vA    <= need;
        amA   <= am_now;
        gcntA <= gcnt;
        grpA  <= take ? src_data : idle;
        if (need) begin
            amcnt <= amcnt + 14'd1;
            if (take) ngrp <= ngrp + 32'd1;
        end
        gcnt <= need ? gcnt + 8'd2 : gcnt - 8'd64;
    end
    assign n_groups = ngrp;

    // ------------------------------------------------------------------
    // Stage B: scrambler x^58 + x^39 + 1 (Clause 49.2.6) over the 256 payload bits of the group
    // ------------------------------------------------------------------
    // The state advances per data group and holds during a marker group (markers are not scrambled).
    reg  [57:0]  scr = 58'h3FF_FFFF_FFFF_FFFF;
    wire [255:0] plain = {grpA[198 +: 64], grpA[132 +: 64], grpA[66 +: 64], grpA[0 +: 64]};
    reg  [255:0] sdata;
    reg  [57:0]  st;
    reg          y;
    integer      n;
    always_comb begin
        st = scr;
        for (n = 0; n < 256; n = n + 1) begin
            y = plain[n] ^ st[38] ^ st[57];
            sdata[n] = y;
            st = {st[56:0], y};
        end
    end
    reg          vB = 1'b0, amB = 1'b0;
    reg  [7:0]   gcntB = 8'd0;
    reg  [65:0]  blkB [0:3];                       // per lane, in serial bit order (see below)
    integer      q;
    initial for (q = 0; q < 4; q = q + 1) blkB[q] = 66'd0;
    always @(posedge clk) begin
        vB    <= vA;
        amB   <= amA;
        gcntB <= gcntA;
        if (vA && !amA) scr <= st;
        // serial order for the gearbox: bit 0 = first sync-header bit (h[1]), bit 1 = second (h[0]), then the payload
        for (q = 0; q < 4; q = q + 1)
            blkB[q] <= {sdata[64*q +: 64], grpA[66*q + 64], grpA[66*q + 65]};   // {payload, first header bit = h[1], second = h[0]}
    end

    // Alignment marker constants of Table 82-2, {M2, M1, M0} with M0 in bits [7:0] (first on the wire).
    function [23:0] marker;
        input [1:0] l;
        case (l)
            2'd0:    marker = 24'h47_76_90;
            2'd1:    marker = 24'hE6_C4_F0;
            2'd2:    marker = 24'h9B_65_C5;
            default: marker = 24'h3D_79_A2;
        endcase
    endfunction
    // BIP-8 of one 66-bit block in serial bit order (Clause 82.2.8, Table 82-3): bit k of the BIP is the parity of
    // the block bits k+2, k+10, k+18, ... (eight bits each), plus the two sync-header bits folded into bits 3 and 4.
    function [7:0] bip66;
        input [65:0] b;
        integer j;
        reg [7:0] r;
        begin
            r = 8'd0;
            for (j = 0; j < 8; j = j + 1) begin
                r[0] = r[0] ^ b[2 + 8*j];
                r[1] = r[1] ^ b[3 + 8*j];
                r[2] = r[2] ^ b[4 + 8*j];
                r[3] = r[3] ^ b[5 + 8*j];
                r[4] = r[4] ^ b[6 + 8*j];
                r[5] = r[5] ^ b[7 + 8*j];
                r[6] = r[6] ^ b[8 + 8*j];
                r[7] = r[7] ^ b[9 + 8*j];
            end
            r[3] = r[3] ^ b[0];
            r[4] = r[4] ^ b[1];
            bip66 = r;
        end
    endfunction

    // ------------------------------------------------------------------
    // Stage C: marker payload with the running BIP, per-lane 66:64 gearbox
    // ------------------------------------------------------------------
    // gb is a 192-bit shift buffer: a new 66-bit block is placed at bit position gcntB (the number of bits already
    // buffered) while the lowest 64 bits leave every cycle. The BIP accumulates over all blocks since the last
    // marker; the marker block itself restarts it (the marker's own BIP covers the marker, as the standard requires).
    wire [63:0] txd [0:3];
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : l
        reg  [7:0]   bip = 8'd0;
        // marker block: control header (serial 1,0), M0..M2, BIP, ~M0..~M2, ~BIP
        wire [65:0]  blk_ser = amB ? {~bip, ~marker(i), bip, marker(i), 1'b0, 1'b1} : blkB[i];
        reg  [191:0] gb = 192'd0;
        always @(posedge clk) begin
            if (vB) begin
                gb  <= ({126'd0, blk_ser} << gcntB) | (gb >> 64);
                bip <= amB ? bip66(blk_ser) : (bip ^ bip66(blk_ser));
            end else
                gb  <= gb >> 64;
        end
        assign txd[i] = gb[63:0] ^ {64{txinv[i]}};
    end endgenerate
    assign txd0 = txd[0];
    assign txd1 = txd[1];
    assign txd2 = txd[2];
    assign txd3 = txd[3];
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// pcs_rx_lane - receive PCS, one lane (runs in that lane's recovered clock)
//
//   64-bit PHY words -> 64:66 gearbox with bit slip -> block lock (Clause 49.2.13 state machine) -> 66-bit blocks
//   with alignment-marker detection
//
// Block lock: while unlocked, every block with an invalid sync header (both bits equal) slips the gearbox by one
// bit; 64 consecutive valid headers give lock. While locked, 16 invalid headers within a window of 64 blocks
// drop the lock again (win/badw).
// Output: one block per bval cycle, together with is_am (this block is an alignment marker: control header,
// bytes 4..6 are the complement of bytes 0..2, bytes 0..2 match one of the four marker constants - the BIP is not
// checked) and am_lane (which logical lane's marker it is, so the aligner can learn the lane mapping).
// ---------------------------------------------------------------------------------------------------------------------
module pcs_rx_lane (
    input  wire        clk,             // this lane's rx_clkout
    input  wire [63:0] rxd,             // rx_parallel_data of the lane
    input  wire        rxinv,           // polarity inversion
    input  wire        rxswap,          // debug: swap the two sync-header bits
    input  wire        clr,             // counter clear (toggle, synchronised inside)
    output reg         bval = 1'b0,     // a block is output this cycle
    output wire [65:0] blk,             // {h, pl}
    output wire        is_am,           // blk is an alignment marker
    output wire [1:0]  am_lane,         // logical lane of that marker
    output reg         lock = 1'b0,     // block lock achieved
    output wire [31:0] cnt_am, cnt_bad, cnt_blk   // {last marker lane, markers}, invalid headers, blocks
);
    // Alignment marker constants of Table 82-2 (same as in pcs_tx).
    function [23:0] marker;
        input [1:0] l;
        case (l)
            2'd0:    marker = 24'h47_76_90;
            2'd1:    marker = 24'hE6_C4_F0;
            2'd2:    marker = 24'h9B_65_C5;
            default: marker = 24'h3D_79_A2;
        endcase
    endfunction

    // ------------------------------------------------------------------
    // Gearbox and block lock
    // ------------------------------------------------------------------
    reg [2:0]   sync_clr = 3'd0;
    reg [1:0]   sync_swap = 2'd0;
    reg [191:0] acc = 192'd0;                      // bit accumulator: received bits, oldest at bit 0
    reg [7:0]   acnt = 8'd0;                       // bits held in acc
    reg [63:0]  w_q = 64'd0;                       // input word after polarity correction
    reg [65:0]  blk_ser = 66'd0;                   // current block in serial order (bit 0 first on the wire)
    reg         slip = 1'b0;                       // discard one bit with the next block (hunting for the header)
    reg [6:0]   good = 7'd0;                       // consecutive valid headers while unlocked
    reg [5:0]   win = 6'd0;                        // 64-block window while locked
    reg [4:0]   badw = 5'd0;                       // invalid headers in the window
    reg [27:0]  n_am = 28'd0;
    reg [31:0]  n_bad = 32'd0, n_blk = 32'd0;
    reg [3:0]   am_id = 4'hF;                      // lane id of the last marker seen (F = none since clear)
    // a block can be taken once 66 bits (67 with a slip) are in the accumulator
    wire        have = (acnt >= (slip ? 8'd67 : 8'd66));
    always @(posedge clk) begin
        sync_clr  <= {sync_clr[1:0], clr};
        sync_swap <= {sync_swap[0], rxswap};
        w_q  <= rxd ^ {64{rxinv}};
        bval <= have;
        if (have) begin
            // take a block (skipping one bit on a slip), append the new word behind the remaining bits
            blk_ser <= slip ? acc[66:1] : acc[65:0];
            acc  <= (acc >> (slip ? 67 : 66)) | ({128'd0, w_q} << (acnt - (slip ? 8'd67 : 8'd66)));
            acnt <= acnt - (slip ? 8'd67 : 8'd66) + 8'd64;
        end else begin
            acc  <= acc | ({128'd0, w_q} << acnt);
            acnt <= acnt + 8'd64;
        end
        slip <= 1'b0;
        if (bval) begin
            if (!lock) begin
                // unlocked: 64 valid headers in a row lock; any invalid header restarts and slips one bit
                if (blk_ser[0] ^ blk_ser[1]) begin
                    if (good == 7'd63) begin
                        lock <= 1'b1;
                        good <= 7'd0;
                        win  <= 6'd0;
                        badw <= 5'd0;
                    end else
                        good <= good + 7'd1;
                end else begin
                    good <= 7'd0;
                    slip <= 1'b1;
                end
            end else begin
                // locked: 16 invalid headers within 64 blocks lose the lock
                win <= win + 6'd1;
                if (!(blk_ser[0] ^ blk_ser[1])) begin
                    if (badw == 5'd15) begin
                        lock <= 1'b0;
                        badw <= 5'd0;
                        good <= 7'd0;
                    end else
                        badw <= badw + 5'd1;
                end
                if (win == 6'd63) badw <= 5'd0;
            end
        end
    end

    // ------------------------------------------------------------------
    // Block output and marker detection
    // ------------------------------------------------------------------
    // h = {first, second} header bit; the payload follows in serial order so no reordering is needed for pl.
    wire [1:0]  h  = sync_swap[1] ? {blk_ser[1], blk_ser[0]} : {blk_ser[0], blk_ser[1]};
    wire [63:0] pl = blk_ser[65:2];
    assign blk = {h, pl};
    wire [23:0] m = pl[23:0];                      // M0..M2 of a marker
    wire        mcomp = (pl[55:32] == ~pl[23:0]);  // bytes 4..6 are the complement of bytes 0..2
    assign is_am = bval && (h == 2'b10) && mcomp && (m == marker(0) || m == marker(1) || m == marker(2) || m == marker(3));
    assign am_lane = (m == marker(0)) ? 2'd0 : (m == marker(1)) ? 2'd1 : (m == marker(2)) ? 2'd2 : 2'd3;

    // ------------------------------------------------------------------
    // Counters
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (sync_clr[1] ^ sync_clr[2]) begin
            n_am  <= 0;
            n_bad <= 0;
            n_blk <= 0;
            am_id <= 4'hF;
        end else if (bval) begin
            n_blk <= n_blk + 32'd1;
            if (!(blk_ser[0] ^ blk_ser[1])) n_bad <= n_bad + 32'd1;
            if (is_am) begin
                n_am  <= n_am + 28'd1;
                am_id <= {2'b00, am_lane};
            end
        end
    end
    assign cnt_am  = {am_id, n_am};
    assign cnt_bad = n_bad;
    assign cnt_blk = n_blk;
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// pcs_rx_align - lane deskew, reorder, marker removal and descrambling: four lanes -> groups
//
//   lane blocks (4 clocks) -> deskew FIFOs (dcfifo, 64 deep) -> heads compared -> lane reorder -> descrambler -> group
//
// Alignment: while not aligned, non-marker heads are popped lane by lane until all four FIFO heads are markers at
// the same time; that consumes the marker group and records the lane mapping (which logical lane arrives on which
// physical lane, from the markers' am_lane). While aligned, every cycle with all four heads present pops one group:
// a full marker group is checked against the mapping (a different mapping = alignment loss), a partial marker
// group means the lanes slipped against each other (loss), anything else is a data group. The first data group
// after alignment only primes the self-synchronising descrambler (58 bits of history) and is not output (warm).
// Everything runs in lane 0's recovered clock; lane FIFOs are written only while that lane has block lock, and
// drained while any lane is unlocked.
// ---------------------------------------------------------------------------------------------------------------------
module pcs_rx_align (
    input  wire         clk,            // output clock (lane 0's recovered clock)
    input  wire [3:0]   lclk,           // lane clocks
    input  wire [3:0]   lval,           // per lane: a block is valid this cycle (bval)
    input  wire [263:0] lblk,           // 4 x 66, physical lane order
    input  wire [3:0]   lam,            // per lane: the block is an alignment marker
    input  wire [7:0]   lamlane,        // 4 x 2: logical lane of that marker
    input  wire [3:0]   llock,          // per lane block lock
    input  wire         clr,            // counter clear (toggle)
    output reg          gvalid = 1'b0,
    output reg  [263:0] gdata = 264'd0, // descrambled group, logical lane order
    output reg          aligned = 1'b0,
    output reg  [7:0]   lanemap = 8'd0, // logical lane of physical lane n in bits [2n+1:2n]
    output wire [31:0]  n_align_loss, n_amgroups
);
    // ------------------------------------------------------------------
    // Deskew FIFOs, one per lane: {is_am, am_lane[1:0], blk[65:0]} = 69 bits
    // ------------------------------------------------------------------
    wire [3:0]   empty, full;
    wire [68:0]  q [0:3];
    reg  [3:0]   rd;
    wire         locked = &llock;
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : f
        dcfifo #(.lpm_width(69), .lpm_numwords(64), .lpm_widthu(6), .lpm_showahead("ON"), .intended_device_family("Arria 10"), .lpm_hint("RAM_BLOCK_TYPE=MLAB"),
                 .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
        fifo (.data({lam[i], lamlane[2*i +: 2], lblk[66*i +: 66]}), .wrreq(lval[i] && llock[i]), .wrclk(lclk[i]),
              .rdreq(rd[i]), .rdclk(clk), .q(q[i]), .rdempty(empty[i]), .wrfull(full[i]),
              .aclr(1'b0), .eccstatus(), .rdfull(), .rdusedw(), .wrempty(), .wrusedw());
    end endgenerate
    wire [3:0] head_am = {q[3][68], q[2][68], q[1][68], q[0][68]};   // the head of each lane FIFO is a marker
    wire       all = ~|empty;                                          // all four heads present
    reg [31:0] loss = 32'd0, amg = 32'd0;
    reg [2:0]  sync_clr = 3'd0;

    // ------------------------------------------------------------------
    // Lane reorder: logical-order group (still scrambled) from the four heads
    // ------------------------------------------------------------------
    reg [263:0] ordered;
    reg [65:0]  hb [0:3];
    integer k, j;
    always_comb begin
        for (k = 0; k < 4; k = k + 1) hb[k] = q[k][65:0];
        ordered = 264'd0;
        for (k = 0; k < 4; k = k + 1)                   // physical lane k carries logical lane lanemap[k]
            for (j = 0; j < 4; j = j + 1)
                if (lanemap[2*k +: 2] == j[1:0]) ordered[66*j +: 66] = hb[k];
    end

    // ------------------------------------------------------------------
    // Self-synchronising descrambler x^58 + x^39 + 1 over the 256 payload bits (state = last 58 scrambled bits)
    // ------------------------------------------------------------------
    reg  [57:0]  dst = 58'd0;
    wire [255:0] sin = {ordered[198 +: 64], ordered[132 +: 64], ordered[66 +: 64], ordered[0 +: 64]};
    reg  [255:0] sout;
    reg  [57:0]  s;
    integer      n;
    always_comb begin
        s = dst;
        for (n = 0; n < 256; n = n + 1) begin
            sout[n] = sin[n] ^ s[38] ^ s[57];
            s = {s[56:0], sin[n]};
        end
    end

    // ------------------------------------------------------------------
    // Pop control and alignment state
    // ------------------------------------------------------------------
    reg  warm = 1'b0;                              // first group after alignment only primes the descrambler
    always_comb begin
        rd = 4'b0000;
        if (!locked) rd = ~empty;                       // drain while unlocked
        else if (!aligned) begin
            if (all && (&head_am)) rd = 4'b1111;        // marker group found on all lanes: consume, align
            else rd = ~empty & ~head_am;                // pop non-marker heads until markers line up
        end else if (all) rd = 4'b1111;
    end
    always @(posedge clk) begin
        sync_clr <= {sync_clr[1:0], clr};
        gvalid <= 1'b0;
        if (!locked) aligned <= 1'b0;
        else if (!aligned) begin
            if (all && (&head_am)) begin
                aligned <= 1'b1;
                warm    <= 1'b0;
                lanemap <= {q[3][67:66], q[2][67:66], q[1][67:66], q[0][67:66]};
            end
        end else if (all) begin
            if (&head_am) begin
                // marker group: the lane mapping must not have changed
                amg <= amg + 32'd1;
                if ({q[3][67:66], q[2][67:66], q[1][67:66], q[0][67:66]} != lanemap) begin
                    aligned <= 1'b0;
                    loss <= loss + 32'd1;
                end
            end else if (|head_am) begin
                aligned <= 1'b0;                        // markers out of step between the lanes
                loss <= loss + 32'd1;
            end else begin
                // data group: sync headers from the ordered blocks, payload from the descrambler
                warm   <= 1'b1;
                gvalid <= warm;
                gdata  <= {ordered[262 +: 2], sout[192 +: 64], ordered[196 +: 2], sout[128 +: 64],
                           ordered[130 +: 2], sout[64 +: 64],  ordered[64 +: 2],  sout[0 +: 64]};
                dst    <= s;
            end
        end
        if (sync_clr[1] ^ sync_clr[2]) begin
            loss <= 32'd0;
            amg  <= 32'd0;
        end
    end
    assign n_align_loss = loss;
    assign n_amgroups   = amg;
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// relay - group-level store-and-forward between two links (the pre-MAC bump-in-the-wire design)
//
// Keeps only the groups that carry frame blocks (S .. T), stores them in a dual-clock FIFO (8192 groups = 256 KB;
// a 50G NIC burst into the 40G link fills 64 KB in about 45 us) and feeds a pcs_tx on the other link. Frames are
// counted into a token FIFO so a frame is only started once it is complete in the data FIFO. Frames are admitted
// whole: a frame that starts while the FIFO is nearly full is dropped completely and its blocks blanked to idles.
// Not used by the Pixelflut top level (rx_mac / fw_fifo / tx_mac in mac40.v do this job at the MAC layer).
// ---------------------------------------------------------------------------------------------------------------------
module relay (
    input  wire         wclk,           // write side: the receiving link's clock
    input  wire         gvalid,
    input  wire [263:0] gdata,
    input  wire         wclr,           // counter clear (toggle), write side
    output wire [31:0]  n_in_frames, n_drops, n_level,
    input  wire         rclk,           // read side: the transmitting link's clock
    input  wire         rclr,           // counter clear (toggle), read side
    output wire         src_valid,      // pcs_tx source interface
    output wire [263:0] src_data,
    input  wire         src_pop,
    output wire [31:0]  n_out_frames
);
    // ------------------------------------------------------------------
    // Write side: frame tracking over the 4 blocks of a group
    // ------------------------------------------------------------------
    // S block: control header, type 0x78. T block: control header, one of the eight terminate types.
    function is_s;
        input [65:0] b;
        is_s = (b[65:64] == 2'b10) && (b[7:0] == 8'h78);
    endfunction
    function is_t;
        input [65:0] b;
        reg [7:0] t;
        begin
            t = b[7:0];
            is_t = (b[65:64] == 2'b10) && (t == 8'h87 || t == 8'h99 || t == 8'hAA || t == 8'hB4 || t == 8'hCC || t == 8'hD2 || t == 8'hE1 || t == 8'hFF);
        end
    endfunction
    reg         inf = 1'b0;                 // inside a frame at the group boundary
    reg         drop = 1'b0;                // the frame in progress is being discarded
    reg [31:0]  nin = 32'd0, ndrop = 32'd0;
    reg [2:0]   sync_wclr = 3'd0;
    wire        wfull, tfull;
    wire [12:0] wused;
    wire        room = (wused < 13'd7800);  // space for a complete maximum-size frame (~10 KB = 320 groups)
    reg         keep, cur;                  // keep: the group carries frame data to store; cur: dropping right now
    reg [2:0]   tcnt, dcnt;                 // frames ending in this group: kept / dropped
    reg         f;
    reg [263:0] wgrp;                       // the group as written (dropped frames' blocks blanked to idles)
    integer     k;
    // a frame that starts while the FIFO is nearly full is dropped completely and its blocks blanked to idles,
    // so the FIFO never holds a partial frame
    always_comb begin
        f = inf;
        cur = drop;
        keep = 1'b0;
        tcnt = 3'd0;
        dcnt = 3'd0;
        wgrp = gdata;
        for (k = 0; k < 4; k = k + 1) begin
            if (is_s(gdata[66*k +: 66])) begin
                f = 1'b1;
                cur = !room;
            end
            if (f && !cur) keep = 1'b1;
            if (cur) wgrp[66*k +: 66] = {2'b10, 64'h1E};
            if (is_t(gdata[66*k +: 66])) begin
                f = 1'b0;
                if (cur) dcnt = dcnt + 3'd1;
                else tcnt = tcnt + 3'd1;
                cur = 1'b0;
            end
        end
    end
    wire wr = gvalid && keep && !wfull && !tfull;
    always @(posedge wclk) begin
        sync_wclr <= {sync_wclr[1:0], wclr};
        if (gvalid) begin
            inf  <= f;
            drop <= cur;
            ndrop <= ndrop + {29'd0, dcnt} + ((keep && (wfull || tfull)) ? 32'd1 : 32'd0);
            if (wr) nin <= nin + {29'd0, tcnt};
        end
        if (sync_wclr[1] ^ sync_wclr[2]) begin
            nin   <= 32'd0;
            ndrop <= 32'd0;
        end
    end

    // ------------------------------------------------------------------
    // Data FIFO (groups) and token FIFO (frames completed per group)
    // ------------------------------------------------------------------
    wire        rempty, tempty;
    wire [2:0]  tq;
    wire [263:0] rq;
    reg         rpop_tok;
    dcfifo #(.lpm_width(264), .lpm_numwords(8192), .lpm_widthu(13), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    dfifo (.data(wgrp), .wrreq(wr), .wrclk(wclk), .rdreq(src_pop), .rdclk(rclk), .q(rq), .rdempty(rempty), .wrfull(wfull),
           .wrusedw(wused), .aclr(1'b0), .eccstatus(), .rdfull(), .rdusedw(), .wrempty());
    dcfifo #(.lpm_width(3), .lpm_numwords(1024), .lpm_widthu(10), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    tfifo (.data(tcnt), .wrreq(wr && tcnt != 3'd0), .wrclk(wclk), .rdreq(rpop_tok), .rdclk(rclk), .q(tq), .rdempty(tempty), .wrfull(tfull),
           .aclr(1'b0), .eccstatus(), .rdfull(), .rdusedw(), .wrempty(), .wrusedw());
    assign n_in_frames = nin;
    assign n_drops     = ndrop;
    assign n_level     = {19'd0, wused};

    // ------------------------------------------------------------------
    // Read side: start a frame only with credit; one idle group after every group that ends a frame
    // ------------------------------------------------------------------
    reg  [7:0]  credit = 8'd0;              // complete frames available in the data FIFO
    reg         gap = 1'b0;                 // insert one idle group (src_valid low) after a frame end
    reg [31:0]  nout = 32'd0;
    reg [2:0]   sync_rclr = 3'd0;
    reg [2:0]   rtcnt;                      // frames ending in the head group
    reg         ropen;                      // a frame is still open at the end of the group (S after the last T)
    always_comb begin
        rtcnt = 3'd0;
        ropen = 1'b0;
        for (k = 0; k < 4; k = k + 1) begin
            if (is_s(rq[66*k +: 66])) ropen = 1'b1;
            if (is_t(rq[66*k +: 66])) begin
                rtcnt = rtcnt + 3'd1;
                ropen = 1'b0;
            end
        end
    end
    // a token may become visible a few cycles before the last group of its frame (two independent dual-clock
    // FIFOs): delay the credit so the data is guaranteed to be there before the frame is started
    reg  [7:0]  tok_dly [0:7];
    integer     d;
    initial for (d = 0; d < 8; d = d + 1) tok_dly[d] = 8'd0;
    always_comb rpop_tok = !tempty && (credit < 8'd200);
    assign src_valid = !rempty && (credit != 8'd0) && !gap;
    assign src_data  = rq;
    always @(posedge rclk) begin
        sync_rclr <= {sync_rclr[1:0], rclr};
        gap <= src_pop && (rtcnt != 3'd0) && !ropen;
        tok_dly[0] <= rpop_tok ? {5'd0, tq} : 8'd0;
        for (d = 1; d < 8; d = d + 1) tok_dly[d] <= tok_dly[d-1];
        credit <= credit + tok_dly[7] - (src_pop ? {5'd0, rtcnt} : 8'd0);
        if (src_pop) nout <= nout + {29'd0, rtcnt};
        if (sync_rclr[1] ^ sync_rclr[2]) nout <= 32'd0;
    end
    assign n_out_frames = nout;
endmodule
