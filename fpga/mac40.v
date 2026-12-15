// SPDX-License-Identifier: MIT
// =====================================================================================================================
// mac40.v - MAC layer on top of the soft 40GBASE-R PCS (pcs40.v)
//
// Position in the datapath:
//   pcs_rx_align -> rx_mac -> pxcore (classifier, TCP engine with a fw_fifo on either side) -> tx_mac -> pcs_tx
// rx_mac and tx_mac run in the link's receive / transmit clock; fw_fifo is a dual-clock FIFO for whole frames
// (store-and-forward) with a descriptor per frame, which this design leaves unused (the modules come from a
// two-port forwarding design where the descriptor tells a frame editor what to do).
//
// Frame-word stream ("fw") used by everything behind rx_mac
//   v      a word is valid this cycle
//   d      256 bits = 32 bytes of frame data; byte i of a word is bits [8i+7:8i] and is the first on the wire,
//          frame byte 0 (destination MAC) is byte 0 of the sop word
//   sop    first word of a frame
//   eop    last word of a frame
//   lb     valid bytes in the last word, 1..32 (32 in every other word)
//   err    with eop: the frame is bad (FCS error, truncated, or terminated by a FIFO flush); the transmitter
//          sends it with an inverted FCS so the receiver drops it
//   rdy    back-pressure from the consumer (a word is transferred when v && rdy)
// The FCS is not part of the stream: rx_mac checks and strips it, tx_mac regenerates it.
//
// PCS group interface (from / to pcs40.v): four 66-bit blocks per cycle, lane k's block in bits [66k+65:66k];
// a group's lane k payload occupies frame bytes 8k..8k+7. Block type bytes:
//   0x78 S (start: the 7 preamble bytes follow), 0x1E idle,
//   0x87 T0, 0x99 T1, 0xAA T2, 0xB4 T3, 0xCC T4, 0xD2 T5, 0xE1 T6, 0xFF T7 (terminate with 0..7 data bytes first)
// A T block's data bytes follow its type byte, so a T block carries its payload shifted up by one byte.
//
// Counters are 32 bits and cleared by a toggle on `clr` (synchronised and edge-detected in each clock domain).
// =====================================================================================================================

// ---------------------------------------------------------------------------------------------------------------------
// rx_mac - aligned PCS groups -> frame words with the FCS checked and stripped, MAC control frames filtered
//
//   [1] realignment: find S/T blocks in the group, extract up to two frame words per cycle (the ending frame's
//       final word and the next frame's first word can share a group)
//   [F] 16-deep dual-push / single-pop word FIFO that serialises those two words
//   [2] FCS strip with one pending word (the 4 FCS bytes may reach back into the previous word)
//       + CRC over the unstripped stream in two steps (data part registered ahead, 32x32 fold)
//   [D] three delay stages so the CRC verdict (bad_q) is settled when the stripped eop word comes out
//   [3] MAC control filter (ethertype 0x8808, PAUSE extraction), error flag, counters
// Output is one word per cycle at most; there is no back-pressure (the FIFO behind it drops whole frames).
// ---------------------------------------------------------------------------------------------------------------------
module rx_mac (
    input  wire         clk,                        // the link's rx clock (lane 0 recovered clock)
    input  wire         gvalid,                     // a descrambled group from pcs_rx_align
    input  wire [263:0] gdata,
    input  wire         clr,                        // counter clear (toggle)
    // frame-word output
    output reg          fv = 1'b0,
    output reg  [255:0] fd = 256'd0,
    output reg          fsop = 1'b0, feop = 1'b0, ferr = 1'b0,
    output reg  [5:0]   flb = 6'd0,
    // counters: frames (good + bad, without control frames), bad FCS or truncated, MAC control frames, runts
    output wire [31:0]  n_frames, n_crc_err, n_ctrl, n_short,
    // received PAUSE frames
    output reg          pz_valid = 1'b0,            // a PAUSE frame (opcode 1) was received: pulse
    output reg  [15:0]  pz_quanta = 16'd0           // its pause time in 512-bit quanta
);
    // S block: control header and type 0x78.
    function is_s;
        input [65:0] b;
        is_s = (b[65:64] == 2'b10) && (b[7:0] == 8'h78);
    endfunction
    // T block: 0..7 = number of data bytes in the terminate block, 8 = not a T block.
    function [3:0] t_len;
        input [65:0] b;
        reg [7:0] t;
        begin
            t = b[7:0];
            t_len = (b[65:64] != 2'b10) ? 4'd8 : (t == 8'h87) ? 4'd0 : (t == 8'h99) ? 4'd1 : (t == 8'hAA) ? 4'd2 : (t == 8'hB4) ? 4'd3 :
                    (t == 8'hCC) ? 4'd4 : (t == 8'hD2) ? 4'd5 : (t == 8'hE1) ? 4'd6 : (t == 8'hFF) ? 4'd7 : 4'd8;
        end
    endfunction

    // ------------------------------------------------------------------
    // Stage 1: realignment, up to two words per cycle (old frame's last + new frame's first)
    // ------------------------------------------------------------------
    // The window `win` holds the payloads of the previous group (low half) and the current group (high half),
    // eight 64-bit blocks. A frame word is the 256 bits starting at block offset sh (1..4) of the window: the
    // frame's first data block is the one after its S block, so a frame whose S block is lane k of the previous
    // group has sh = k + 1. Since every group delivers exactly 4 blocks, sh stays constant for the whole frame.
    reg  [263:0] gp = 264'd0;                        // previous group
    reg          inf = 1'b0;                         // current frame open
    reg          first = 1'b0;                       // its next word is the first
    reg  [2:0]   sh = 3'd1;                          // offset of its first data block in the window (1..4)
    // A frame whose T block lies beyond the current word's 4 blocks has a final word that can only be taken next
    // cycle (when those blocks are in the low half of the window): `ending` carries that frame's parameters.
    reg          ending = 1'b0;                      // previous frame: T seen in the last group beyond that cycle's word
    reg  [2:0]   endsh = 3'd1, endq = 3'd0;          // its shift, and the lane of its T block
    reg  [3:0]   endn = 4'd0;                        // data bytes in that T block
    reg          endfirst = 1'b0;                    // its final word is also its first (frame within one group)
    // window payloads; a T block's data bytes follow its type byte, so they are shifted down by one byte here
    reg  [3:0]   gp_tm = 4'd0;                       // which blocks of gp are T blocks
    wire [3:0]   gd_tm = {t_len(gdata[198 +: 66]) != 4'd8, t_len(gdata[132 +: 66]) != 4'd8, t_len(gdata[66 +: 66]) != 4'd8, t_len(gdata[0 +: 66]) != 4'd8};
    function [63:0] pay;
        input [63:0] b;
        input t;
        pay = t ? {8'd0, b[63:8]} : b;
    endfunction
    wire [511:0] win = {pay(gdata[198 +: 64], gd_tm[3]), pay(gdata[132 +: 64], gd_tm[2]), pay(gdata[66 +: 64], gd_tm[1]), pay(gdata[0 +: 64], gd_tm[0]),
                        pay(gp[198 +: 64], gp_tm[3]), pay(gp[132 +: 64], gp_tm[2]), pay(gp[66 +: 64], gp_tm[1]), pay(gp[0 +: 64], gp_tm[0])};
    wire [255:0] word  = win[64*sh +: 256];          // the current frame's word
    wire [255:0] wordE = win[64*endsh +: 256];       // the ending frame's final word
    // S and T blocks in the current group (lowest lane wins if there are several)
    reg  [3:0]  s_at, t_at, t_n;
    reg         s_found, t_found;
    integer k;
    always_comb begin
        s_found = 1'b0;
        s_at = 4'd0;
        t_found = 1'b0;
        t_at = 4'd0;
        t_n = 4'd0;
        for (k = 3; k >= 0; k = k - 1) begin         // lowest index wins
            if (is_s(gdata[66*k +: 66])) begin
                s_found = 1'b1;
                s_at = k[3:0];
            end
            if (t_len(gdata[66*k +: 66]) != 4'd8) begin
                t_found = 1'b1;
                t_at = k[3:0];
                t_n = t_len(gdata[66*k +: 66]);
            end
        end
    end
    // Words produced this cycle: A = the ending frame's final word, B = the current frame's word.
    // b_fe = forced error: a new S arrived while this frame was still open (truncated frame).
    reg          a_v, a_sop, b_v, b_sop, b_eop, b_fe;
    reg  [5:0]   a_lb, b_lb;
    reg          n_inf, n_first, n_ending, n_endfirst;   // next state
    reg  [2:0]   n_sh, n_endsh, n_endq;
    reg  [3:0]   n_endn;
    wire         s_after_t = s_found && (!t_found || s_at > t_at);
    always_comb begin
        a_v = 1'b0;
        a_sop = 1'b0;
        a_lb = 6'd0;
        b_v = 1'b0;
        b_sop = 1'b0;
        b_eop = 1'b0;
        b_fe = 1'b0;
        b_lb = 6'd32;
        // hold the state across invalid (marker) cycles
        n_inf = inf;
        n_first = first;
        n_sh = sh;
        n_ending = ending && !gvalid;
        n_endsh = endsh;
        n_endq = endq;
        n_endn = endn;
        n_endfirst = endfirst;
        if (gvalid) begin
            // the frame that ended in the previous group: its last word is complete now
            // (valid bytes = 8 per block between its first block and the T block, plus the T block's data bytes)
            if (ending) begin
                a_v = 1'b1;
                a_sop = endfirst;
                a_lb = {endq - endsh, 3'd0} + {2'd0, endn};
            end
            if (inf) begin
                b_v = 1'b1;
                b_sop = first;
                n_first = 1'b0;
                if (t_found && ({1'b0, t_at[2:0]} < {1'b0, sh})) begin       // T inside this word
                    b_eop = 1'b1;
                    b_lb = {3'd4 + t_at[2:0] - sh, 3'd0} + {2'd0, t_n};
                    n_inf = 1'b0;
                end else if (t_found && t_at[2:0] == sh && t_n == 4'd0) begin // T0 right behind this word: it is the full final word
                    b_eop = 1'b1;                                           // (else an empty final word follows and a run of
                    b_lb = 6'd32;                                           // 64-byte frames needs 3 words per 2.75 cycles)
                    n_inf = 1'b0;
                end else if (t_found) begin                                 // T beyond this word: final word next cycle
                    n_ending = 1'b1;
                    n_endsh = sh;
                    n_endq = t_at[2:0];
                    n_endn = t_n;
                    n_endfirst = 1'b0;
                    n_inf = 1'b0;
                end else if (s_found) begin                                 // a new frame starts before this one ended: truncated
                    b_eop = 1'b1;
                    b_fe = 1'b1;
                    n_inf = 1'b0;
                end
            end else if (s_found && t_found && t_at > s_at) begin          // frame starts and ends in this group
                n_ending = 1'b1;
                n_endsh = s_at[2:0] + 3'd1;
                n_endq = t_at[2:0];
                n_endn = t_n;
                n_endfirst = 1'b1;
            end
            // a new frame opens (unless it was the one-group frame handled just above)
            if (s_after_t && !(s_found && t_found && t_at > s_at && !inf)) begin
                n_inf = 1'b1;
                n_first = 1'b1;
                n_sh = s_at[2:0] + 3'd1;
            end
        end
    end
    always @(posedge clk) begin
        if (gvalid) begin
            gp <= gdata;
            gp_tm <= gd_tm;
        end
        inf <= n_inf;
        first <= n_first;
        sh <= n_sh;
        ending <= n_ending;
        endsh <= n_endsh;
        endq <= n_endq;
        endn <= n_endn;
        endfirst <= n_endfirst;
    end

    // ------------------------------------------------------------------
    // Dual-push / single-pop word FIFO (16 deep)
    // ------------------------------------------------------------------
    // Stage 1 can produce two words in one cycle (A and B) but only every 33rd cycle is a marker group without
    // data, so on average less than one word per cycle arrives; 16 entries absorb the bursts.
    reg  [264:0] q [0:15];                           // {fe, sop, eop, lb[5:0], data} = 1+1+1+6+256 = 265
    reg  [4:0]   wp = 5'd0, rp = 5'd0;               // 5-bit pointers: lvl = wp - rp distinguishes empty from full
    wire [4:0]   lvl = wp - rp;
    wire         q_empty = (lvl == 5'd0);
    integer      qi;
    initial for (qi = 0; qi < 16; qi = qi + 1) q[qi] = 265'd0;
    always @(posedge clk) begin
        if (a_v) q[wp[3:0]] <= {1'b0, a_sop, 1'b1, a_lb, wordE};            // A is always a final word
        if (b_v) q[(wp + {4'd0, a_v}) & 5'h0F] <= {b_fe, b_sop, b_eop, b_lb, word};
        wp <= wp + {4'd0, a_v} + {4'd0, b_v};
        if (!q_empty) rp <= rp + 5'd1;
    end
    reg          w_v = 1'b0;                         // FIFO output registered: the read mux is off the CRC path
    reg  [264:0] w = 265'd0;
    always @(posedge clk) begin
        w_v <= !q_empty;
        w <= q[rp[3:0]];
    end
    wire         w_sop = w[263], w_eop = w[262], w_fe = w[264];
    wire [5:0]   w_lb  = w[261:256];
    wire [255:0] w_d   = w[255:0];

    // ------------------------------------------------------------------
    // Stage 2: FCS strip with one pending word; CRC on the unstripped stream
    // ------------------------------------------------------------------
    // Every word is held back one step (p* = pending) because the 4 FCS bytes of the frame end may lie partly or
    // completely in the previous word: an eop word with lb <= 4 contains nothing but FCS, so the pending word
    // becomes the eop word with 28 + lb valid bytes. A final word with lb > 4 just loses 4 bytes.
    // e* is the stripped output of this stage; eshort flags a runt (a frame that ends inside its FCS).
    reg          pv = 1'b0, psop = 1'b0, pfinal = 1'b0, pfe = 1'b0, efe = 1'b0;
    reg  [5:0]   plb = 6'd32;
    reg  [255:0] pd = 256'd0;
    reg          ev = 1'b0, esop = 1'b0, eeop = 1'b0, eshort = 1'b0;
    reg  [5:0]   elb = 6'd32;
    reg  [255:0] ed = 256'd0;
    always @(posedge clk) begin
        ev <= 1'b0;
        esop <= 1'b0;
        eeop <= 1'b0;
        elb <= 6'd32;
        eshort <= 1'b0;
        efe <= 1'b0;
        if (pv && pfinal) begin
            // flush a stored final word (its FCS was entirely within it)
            ev <= 1'b1;
            esop <= psop;
            eeop <= 1'b1;
            ed <= pd;
            elb <= plb;
            efe <= pfe;
            pv <= 1'b0;
            pfinal <= 1'b0;
            if (w_v) begin
                // and store the word arriving at the same time (the next frame's first word)
                pv <= 1'b1;
                psop <= w_sop;
                pd <= w_d;
                plb <= w_eop ? w_lb - 6'd4 : 6'd32;
                pfinal <= w_eop;
                pfe <= w_fe;
                if (w_eop && w_lb <= 6'd4) begin        // a one-word frame of FCS only: runt
                    pv <= 1'b0;
                    pfinal <= 1'b0;
                    eshort <= 1'b1;
                end
            end
        end else if (w_v) begin
            if (w_eop && !w_sop && pv && (w_lb <= 6'd4)) begin
                // FCS reaches into the previous word: the pending word is the frame's last word
                ev <= 1'b1;
                esop <= psop;
                eeop <= 1'b1;
                ed <= pd;
                elb <= 6'd28 + w_lb;
                efe <= w_fe;
                pv <= 1'b0;
            end else begin
                // release the pending word, store this one
                if (pv) begin
                    ev <= 1'b1;
                    esop <= psop;
                    ed <= pd;
                end
                if (w_eop && (w_lb <= 6'd4)) begin      // runt
                    pv <= 1'b0;
                    eshort <= 1'b1;
                end else begin
                    pv <= 1'b1;
                    psop <= w_sop;
                    pd <= w_d;
                    plb <= w_eop ? w_lb - 6'd4 : 6'd32;
                    pfinal <= w_eop;
                    pfe <= w_fe;
                end
            end
        end
    end
    // CRC-32 over the unstripped words in two steps (crc32_256.v): the data part (256 -> 32 XOR trees, invalid
    // bytes zeroed) is computed one cycle ahead and registered; the running CRC then only folds its own 32 -> 32
    // matrix with that register, so the feedback loop is short. A frame with a correct FCS leaves the residue
    // 0xDEBB20E3 (the CRC of data + FCS with this register convention).
    reg         w2_v = 1'b0, w2_sop = 1'b0, w2_eop = 1'b0;
    reg  [5:0]  w2_lb = 6'd32;
    reg  [31:0] dpart_q = 32'd0;
    wire [31:0] dpart, cpart;
    crc32_256_d u_crcd (.data(w_d), .nbytes(w_eop ? w_lb : 6'd32), .dpart(dpart));
    always @(posedge clk) begin
        w2_v <= w_v;
        w2_sop <= w_sop;
        w2_eop <= w_eop;
        w2_lb <= w_lb;
        dpart_q <= dpart;
    end
    reg  [31:0] crc = 32'hFFFF_FFFF, crc_q = 32'd0;
    reg  [5:0]  nb_q = 6'd32;
    reg         fin_v = 1'b0;
    wire [31:0] crc_out;
    crc32_256_c u_crcc (.crc_in(w2_sop ? 32'hFFFF_FFFF : crc), .cpart(cpart));
    wire [31:0] crc_full = cpart ^ dpart_q;
    crc32_fin u_fin (.crc_full(crc_q), .nbytes(nb_q), .crc_out(crc_out));
    reg        bad_q = 1'b0, fin_v2 = 1'b0;
    reg [31:0] fin_q = 32'd0;
    always @(posedge clk) begin
        fin_v <= w2_v && w2_eop;
        fin_v2 <= fin_v;
        if (w2_v) begin
            crc <= crc_full;
            crc_q <= crc_full;
            nb_q <= w2_eop ? w2_lb : 6'd32;
        end
        if (fin_v) fin_q <= crc_out;                                  // finalisation (33-way mux of XOR networks) registered,
        if (fin_v2) bad_q <= (fin_q != 32'hDEBB_20E3);                // compare one cycle later: bad_q is valid 4 cycles after the eop word
    end

    // ------------------------------------------------------------------
    // Delay stages: bad_q must be settled when the (stripped) eop word comes out
    // ------------------------------------------------------------------
    // The stripped eop word leaves stage 2 at most one cycle after the unstripped eop word entered; bad_q is
    // valid four cycles after that word (w -> w2 -> crc_q -> fin_q -> bad_q), so three delay stages put the
    // eop word and its verdict in the same cycle at stage 3.
    reg          d0v = 1'b0, d0sop = 1'b0, d0eop = 1'b0, d0fe = 1'b0;
    reg  [5:0]   d0lb = 6'd32;
    reg  [255:0] d0d = 256'd0;
    reg          d1v = 1'b0, d1sop = 1'b0, d1eop = 1'b0, d2v = 1'b0, d2sop = 1'b0, d2eop = 1'b0, d1fe = 1'b0, d2fe = 1'b0;
    reg  [5:0]   d1lb = 6'd32, d2lb = 6'd32;
    reg  [255:0] d1d = 256'd0, d2d = 256'd0;
    always @(posedge clk) begin
        d0v <= ev;
        d0sop <= esop;
        d0eop <= eeop;
        d0lb <= elb;
        d0d <= ed;
        d0fe <= efe;
        d1v <= d0v;
        d1sop <= d0sop;
        d1eop <= d0eop;
        d1lb <= d0lb;
        d1d <= d0d;
        d1fe <= d0fe;
        d2v <= d1v;
        d2sop <= d1sop;
        d2eop <= d1eop;
        d2lb <= d1lb;
        d2d <= d1d;
        d2fe <= d1fe;
    end

    // ------------------------------------------------------------------
    // Stage 3: MAC-control filter, error flag, counters
    // ------------------------------------------------------------------
    // MAC control frames (ethertype 0x8808 at bytes 12..13) are consumed here and never reach the forwarding
    // path. A PAUSE frame (opcode 0x0001 at bytes 14..15) reports its quanta (bytes 16..17, big-endian) to the
    // top level, which stalls this side's transmitter. `skip` remembers the decision for the frame's later words.
    reg        skip = 1'b0;
    wire       is_ctrl = d2sop && (d2d[8*12 +: 16] == 16'h0888);      // ethertype 0x8808 = MAC control (PAUSE), byte-swapped in the word
    reg [31:0] cnt_frames = 32'd0, cnt_crc = 32'd0, cnt_ctrl = 32'd0, cnt_short = 32'd0;
    reg [2:0]  sync_clr = 3'd0;
    always @(posedge clk) begin
        sync_clr <= {sync_clr[1:0], clr};
        fv <= 1'b0;
        fsop <= 1'b0;
        feop <= 1'b0;
        ferr <= 1'b0;
        pz_valid <= 1'b0;
        if (d2v && d2sop && is_ctrl && (d2d[8*14 +: 16] == 16'h0100)) begin
            pz_valid <= 1'b1;
            pz_quanta <= {d2d[8*16 +: 8], d2d[8*17 +: 8]};
        end
        if (d2v) begin
            if (d2sop) skip <= is_ctrl;
            if (!(d2sop ? is_ctrl : skip)) begin
                fv <= 1'b1;
                fsop <= d2sop;
                feop <= d2eop;
                fd <= d2d;
                flb <= d2lb;
                ferr <= d2eop && (bad_q || d2fe);
            end
            if (d2eop) begin
                if (d2sop ? is_ctrl : skip) cnt_ctrl <= cnt_ctrl + 32'd1;
                else begin
                    cnt_frames <= cnt_frames + 32'd1;
                    if (bad_q || d2fe) cnt_crc <= cnt_crc + 32'd1;
                end
            end
        end
        if (eshort) cnt_short <= cnt_short + 32'd1;
        if (sync_clr[1] ^ sync_clr[2]) begin
            cnt_frames <= 0;
            cnt_crc <= 0;
            cnt_ctrl <= 0;
            cnt_short <= 0;
        end
    end
    assign n_frames  = cnt_frames;
    assign n_crc_err = cnt_crc;
    assign n_ctrl    = cnt_ctrl;
    assign n_short   = cnt_short;
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// fw_fifo - dual-clock frame-word FIFO, whole frames only, one descriptor token per frame
//
// Two Intel dcfifo instances cross from the write clock (the receiving link) into the read clock (the
// transmitting link):
//   data FIFO   DEPTH x 265 bits {err, sop, eop, lb, data}
//   token FIFO  1024 x 199 bits, one entry per frame = the frame's descriptor (what the editor should do with it),
//               written together with the frame's eop word
//
// Whole-frame admission: a frame is accepted only if 512 words (16 KB, more than any jumbo frame) are free
// when its sop word arrives, otherwise the complete frame is dropped (counted in n_drop); so the FIFO never holds
// a partial frame and the read side never has to wait for data mid-frame.
//
// Token rules (the read side)
//   * A frame is started only when its token is the head of the token FIFO AND has been for tok_wait = 4 cycles.
//     The two FIFOs synchronise independently, so the token can become visible before the data words written
//     before it; the wait covers that difference.
//   * The token is popped together with the frame's last word (inframe_pop); odesc is valid for the whole frame.
//   * odesc is the token registered once (tq_r). It is stable from 4 cycles before the frame starts until the
//     pop, so the extra cycle costs nothing and takes the RAM read out of the editor's descriptor paths.
//
//   !! Do not use dcfifo's add_ram_output_register("ON") together with lpm_showahead("ON") here. It was tried
//   !! instead of tq_r (build v16h) and misbehaves on Arria 10 hardware: frames were edited with another frame's
//   !! descriptor. No simulation model (the bundled sim/dcfifo.v or Intel's altera_mf.v) shows the problem.
//
// arst (write-clock domain, e.g. "lanes not aligned" or transceiver reset): both FIFOs are cleared while it is
// high - the write clock is the transceiver's recovered clock and the pointers are not trustworthy before lock.
// aclr is asserted at once and released only after the read side has seen it too (arst_r), and a frame the read
// side was in the middle of is terminated with one eop word flagged err (flush), so the editor and MAC behind it
// finish instead of waiting forever.
// ---------------------------------------------------------------------------------------------------------------------
module fw_fifo #(parameter DEPTH = 8192, parameter AW = $clog2(DEPTH)) (
    // write side (receiving link's clock)
    input  wire         wclk, wclr, arst,            // clock, counter clear (toggle), asynchronous clear (level)
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    input  wire [198:0] idesc,                      // frame descriptor, sampled with the eop word
    output wire [31:0]  n_in, n_drop, n_level,      // frames written, frames dropped, words used
    // read side (transmitting link's clock)
    input  wire         rclk, rclr,
    output wire         ov, osop, oeop, oerr,
    output wire [5:0]   olb,
    output wire [255:0] od,
    output wire [198:0] odesc,                      // descriptor of the frame being read
    input  wire         ordy,                       // pop
    output wire [31:0]  n_out,                      // frames read
    output wire [AW-1:0] r_used,                    // words used, seen from the read clock (reads 0 when completely full)
    output wire [31:0]  dbg
);
    // Whole-frame admission: a frame is written only when 512 words are free; its descriptor goes into the token FIFO with
    // the last word. The read side starts a frame only when its token is visible (a few cycles after it appears, so the
    // data words written before it are visible too) and pops the token with the frame's last word.
    // ------------------------------------------------------------------
    // Write side: admission and drop tracking
    // ------------------------------------------------------------------
    wire        wfull, tfull, rempty, tempty;
    wire [AW-1:0] wused;
    reg         drop = 1'b0;                        // the frame in progress was refused at its sop
    reg  [31:0] nin = 32'd0, ndrop = 32'd0, nout = 32'd0;
    reg  [2:0]  sync_wclr = 3'd0, sync_rclr = 3'd0;
    reg         room = 1'b0;                        // registered (one word of margin): the used-count compare is off the write path
    always @(posedge wclk) room <= (wused < DEPTH - 513);                            // whole-frame admission: 512 words free
    reg  [1:0]  arst_rs = 2'b11;                    // arst seen from the read clock
    always @(posedge rclk) arst_rs <= {arst_rs[0], arst};
    wire        arst_r = arst_rs[1];
    wire        aclr = arst || arst_r;              // asserted at once, released only when both domains have seen it low
    wire        start_drop = iv && isop && (!room || wfull || tfull || arst);
    wire        wr = iv && !arst && !(isop ? (!room || wfull || tfull) : drop);
    always @(posedge wclk) begin
        sync_wclr <= {sync_wclr[1:0], wclr};
        if (iv && isop) drop <= start_drop;
        if (iv && ieop) begin
            if (wr) nin <= nin + 32'd1;
            else ndrop <= ndrop + 32'd1;
        end
        if (sync_wclr[1] ^ sync_wclr[2]) begin
            nin <= 32'd0;
            ndrop <= 32'd0;
        end
    end

    // ------------------------------------------------------------------
    // The two dual-clock FIFOs (show-ahead: q is the head, rdreq pops it)
    // ------------------------------------------------------------------
    wire [264:0] rq;
    dcfifo #(.lpm_width(265), .lpm_numwords(DEPTH), .lpm_widthu(AW), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    dfifo (.data({ierr, isop, ieop, ilb, id}), .wrreq(wr), .wrclk(wclk), .rdreq(ordy && ov), .rdclk(rclk), .q(rq), .rdempty(rempty), .wrfull(wfull),
           .wrusedw(wused), .aclr(aclr), .eccstatus(), .rdfull(), .rdusedw(r_used), .wrempty());
    wire [198:0] tq;
    wire         inframe_pop = ordy && ov && oeop;  // the frame's last word leaves: pop its token too
    dcfifo #(.lpm_width(199), .lpm_numwords(1024), .lpm_widthu(10), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    tfifo (.data(idesc), .wrreq(wr && ieop), .wrclk(wclk), .rdreq(inframe_pop), .rdclk(rclk), .q(tq), .rdempty(tempty), .wrfull(tfull),
           .aclr(aclr), .eccstatus(), .rdfull(), .rdusedw(), .wrempty(), .wrusedw());
    assign n_in = nin;
    assign n_drop = ndrop;
    assign n_level = {{(32-AW){1'b0}}, wused};

    // ------------------------------------------------------------------
    // Read side: frame start gating, flush on clear, counters
    // ------------------------------------------------------------------
    reg  [2:0] tok_wait = 3'd4;                   // cycles to wait after a token becomes the head before starting its frame
    reg        inframe = 1'b0, flush = 1'b0;      // flush: terminate the frame being read when the FIFO is cleared under it
    always @(posedge rclk) begin
        sync_rclr <= {sync_rclr[1:0], rclr};
        if (tempty || inframe_pop || arst_r) tok_wait <= 3'd4;
        else if (tok_wait != 3'd0) tok_wait <= tok_wait - 3'd1;
        if (ordy && ov) inframe <= !oeop;
        if (arst_r && inframe && !flush) flush <= 1'b1;
        if (flush && ordy) flush <= 1'b0;
        if (inframe_pop) nout <= nout + 32'd1;
        if (sync_rclr[1] ^ sync_rclr[2]) nout <= 32'd0;
    end
    // a word is offered mid-frame whenever data is there, at a frame start only after the token wait;
    // during a flush one artificial eop word with err set and no data
    assign ov = flush || (!arst_r && !rempty && !tempty && (inframe || tok_wait == 3'd0));
    assign {oerr, osop, oeop, olb, od} = flush ? {1'b1, 1'b0, 1'b1, 6'd32, 256'd0} : rq;
    // The token is registered once: it is stable for four cycles before its frame starts (tok_wait) and until its pop, and the
    // RAM read behind tq then no longer reaches the editor's descriptor registers directly (the path that missed timing).
    // (dcfifo's add_ram_output_register in show-ahead mode was tried instead and misbehaved on hardware: frames were edited
    // with another frame's descriptor - see the module header.)
    reg  [198:0] tq_r = 199'd0;
    always @(posedge rclk) tq_r <= tq;
    assign odesc = tq_r;
    assign n_out = nout;
    wire [12:0] wused13 = wused;
    assign dbg = {wused13, 3'd0, wfull, tfull, rempty, tempty, 4'd0, 4'd0, inframe, tok_wait};
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// tx_mac - frame words -> PCS groups: preamble, FCS, terminate block, inter-frame gap, PAUSE handling
//
//   input mux   main stream or a locally generated PAUSE frame (two words); the main stream is held between frames
//               while a received PAUSE is in effect (hold timer)
//   stage 0     register the muxed word (the FIFO RAM output must not feed the CRC network directly); pad short
//               frames to 60 bytes
//   stage 1     running CRC over the frame (crc32_256)
//   stage 2     FCS finalisation; the FCS is inverted for a frame flagged err so the receiver drops it
//   builder     66-bit blocks into a queue: S block (preamble), data, the final word extended by the 4 FCS bytes
//               (up to 36 bytes), T block, then idle blocks for an inter-frame gap of at least 12 bytes; four
//               blocks per cycle leave as a group, so a frame starts in whichever lane is next
// The pipeline advances while the block queue has room for one more word (adv).
// ---------------------------------------------------------------------------------------------------------------------
module tx_mac (
    input  wire         clk,                        // the link's tx clock
    // frame-word input
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    output wire         irdy,
    // PAUSE generation (this side's FIFO is filling up)
    input  wire         pause_req,                  // pulse: send one PAUSE frame with pause_quanta
    input  wire [15:0]  pause_quanta,               // 0 = XON, 0xFFFF = XOFF for the maximum time
    // PAUSE reception (the link partner asked us to stop)
    input  wire         hold_req,                   // pulse: link partner asked us to pause for hold_quanta (512 bit times each)
    input  wire [15:0]  hold_quanta,
    input  wire [3:0]   quantum_cycles,             // tx clock cycles per pause quantum (2 for 4 x 12.89 or 4 x 10.3125 at 64 bit/cycle/lane)
    input  wire [47:0]  src_mac,                    // source MAC of generated PAUSE frames
    // group output to pcs_tx
    output reg          gv = 1'b0,
    output reg  [263:0] gd = 264'd0,
    input  wire         gpop,
    input  wire         clr,                        // counter clear (toggle)
    output wire [31:0]  n_frames, n_pause,          // frames sent (without PAUSE frames), PAUSE frames sent
    output wire [31:0]  dbg
);
    localparam [65:0] IDLE = {2'b10, 64'h0000_0000_0000_001E};                                   // idle control block
    localparam [65:0] SBLK = {2'b10, 8'hD5, 8'h55, 8'h55, 8'h55, 8'h55, 8'h55, 8'h55, 8'h78};    // S block: type 0x78, preamble 55..55 D5
    // Terminate block type byte for n = 0..7 data bytes in the block.
    function [7:0] tbyte;
        input [3:0] n;
        case (n)
            0: tbyte = 8'h87;
            1: tbyte = 8'h99;
            2: tbyte = 8'hAA;
            3: tbyte = 8'hB4;
            4: tbyte = 8'hCC;
            5: tbyte = 8'hD2;
            6: tbyte = 8'hE1;
            default: tbyte = 8'hFF;
        endcase
    endfunction
    // Make a block from up to 8 bytes: n = valid data bytes (0..8), term = this block terminates the frame (T_n).
    // 8 valid bytes give a data block; fewer without term give an idle (only happens after the frame end).
    function [65:0] mkblk;
        input [63:0] bytes;
        input [3:0] n;
        input term;
        reg [63:0] p;
        integer i;
        begin
            if (n == 4'd8) mkblk = {2'b01, bytes};
            else if (!term) mkblk = IDLE;
            else begin
                p = 64'd0;
                p[7:0] = tbyte(n);
                for (i = 0; i < 7; i = i + 1) if (i < n) p[8*(i+1) +: 8] = bytes[8*i +: 8];
                mkblk = {2'b10, p};
            end
        end
    endfunction

    // ------------------------------------------------------------------
    // PAUSE frame source (two words, 60 bytes + FCS)
    // ------------------------------------------------------------------
    // Layout (byte 0 first): dst 01:80:C2:00:00:01, src = src_mac, ethertype 0x8808, opcode 0x0001,
    // pause_time (2 bytes, big-endian), 42 bytes of zero padding.
    reg        pz_pend = 1'b0, pz_act = 1'b0, pz_idx = 1'b0;   // request pending, frame being sent, word index
    reg [15:0] pz_q = 16'd0;
    wire [511:0] pz_frame = {176'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0,
                             pz_q[7:0], pz_q[15:8], 8'h01, 8'h00, 8'h08, 8'h88,
                             src_mac[7:0], src_mac[15:8], src_mac[23:16], src_mac[31:24], src_mac[39:32], src_mac[47:40],
                             8'h01, 8'h00, 8'h00, 8'hC2, 8'h80, 8'h01};   // 60 bytes: dst 01:80:C2:00:00:01, src, 8808, opcode 1, quanta, pad

    // ------------------------------------------------------------------
    // Input mux: main stream / PAUSE frame, hold timer
    // ------------------------------------------------------------------
    reg          inframe = 1'b0;                     // between sop and eop of the main input
    wire         adv;                                // pipeline advance (builder can take a word)
    wire         take_pz = pz_act;
    // pause timer: no new frame of the main stream is started while it runs (our own PAUSE frames still go out);
    // one quantum = 512 bit times = quantum_cycles clock cycles
    reg  [15:0]  hold_q = 16'd0;
    reg  [3:0]   hold_sub = 4'd0;
    wire         holding = (hold_q != 16'd0);
    always @(posedge clk) begin
        if (hold_req) begin
            hold_q <= hold_quanta;
            hold_sub <= 4'd0;
        end else if (holding) begin
            if (hold_sub + 4'd1 >= quantum_cycles) begin
                hold_sub <= 4'd0;
                hold_q <= hold_q - 16'd1;
            end else
                hold_sub <= hold_sub + 4'd1;
        end
    end
    wire         blocked = holding && !inframe && !take_pz;   // between frames while paused
    wire         s_v   = take_pz ? 1'b1 : (iv && !blocked);
    wire         s_sop = take_pz ? (pz_idx == 1'b0) : isop;
    wire         s_eop = take_pz ? (pz_idx == 1'b1) : ieop;
    wire         s_err = take_pz ? 1'b0 : ierr;
    wire [5:0]   s_lb  = take_pz ? (pz_idx ? 6'd28 : 6'd32) : ilb;
    wire [255:0] s_d   = take_pz ? (pz_idx ? pz_frame[511:256] : pz_frame[255:0]) : id;
    assign irdy = adv && !take_pz && !blocked;
    always @(posedge clk) begin
        if (pause_req) begin
            pz_pend <= 1'b1;
            pz_q <= pause_quanta;
        end
        if (adv && s_v) begin
            if (!take_pz) inframe <= !s_eop;
            else begin
                pz_idx <= ~pz_idx;
                if (s_eop) begin
                    pz_act <= 1'b0;
                    pz_idx <= 1'b0;
                end
            end
        end
        // a pending PAUSE frame starts as soon as the main stream is between frames
        if (pz_pend && !pz_act && !inframe && !(adv && iv && !ieop)) begin
            pz_act <= 1'b1;
            pz_pend <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // Stage 0: register the (muxed) input word - the FIFO RAM output must not feed the CRC network directly.
    // ------------------------------------------------------------------
    // Minimum frame size: a frame whose second word ends before byte 60 (e.g. after a VLAN pop) is zero-padded to 60
    // bytes here so the FCS covers the padding and the far MAC does not see a runt. Bytes beyond lb are zeroed in
    // every eop word so the CRC network sees defined data.
    reg          v0 = 1'b0, sop0 = 1'b0, eop0 = 1'b0, err0 = 1'b0;
    reg  [5:0]   lb0 = 6'd32;
    reg  [255:0] d0 = 256'd0;
    reg          second = 1'b0;                      // the word being accepted is the frame's second word
    wire         pad   = s_eop && second && (s_lb < 6'd28);
    wire [5:0]   s_lbp = pad ? 6'd28 : s_lb;
    reg  [255:0] s_dp;
    integer      pb;
    always @* begin
        s_dp = s_d;
        for (pb = 0; pb < 32; pb = pb + 1) if (s_eop && pb >= s_lb) s_dp[8*pb +: 8] = 8'd0;
    end
    always @(posedge clk) if (adv) begin
        v0 <= s_v;
        sop0 <= s_sop;
        eop0 <= s_eop;
        err0 <= s_err;
        lb0 <= s_lbp;
        d0 <= s_dp;
        if (s_v) second <= s_sop;
    end

    // ------------------------------------------------------------------
    // Stage 1: running CRC (crc32_256: 256 bits per cycle, bytes >= nbytes ignored)
    // ------------------------------------------------------------------
    reg          v1 = 1'b0, sop1 = 1'b0, eop1 = 1'b0, err1 = 1'b0;
    reg  [5:0]   lb1 = 6'd32;
    reg  [255:0] d1 = 256'd0;
    reg  [31:0]  crc = 32'hFFFF_FFFF;
    wire [31:0]  crc_full;
    crc32_256 u_crc (.crc_in(sop0 ? 32'hFFFF_FFFF : crc), .data(d0), .nbytes(eop0 ? lb0 : 6'd32), .crc_full(crc_full));
    reg  [31:0]  cf1 = 32'd0;
    always @(posedge clk) if (adv) begin
        v1 <= v0;
        sop1 <= sop0;
        eop1 <= eop0;
        err1 <= err0;
        lb1 <= lb0;
        d1 <= d0;
        cf1 <= crc_full;
        if (v0) crc <= crc_full;
    end

    // ------------------------------------------------------------------
    // Stage 2: FCS (finalised for the last word's byte count, inverted again = ~crc; corrupted for err frames)
    // ------------------------------------------------------------------
    wire [31:0]  crc_out;
    crc32_fin u_fin (.crc_full(cf1), .nbytes(eop1 ? lb1 : 6'd32), .crc_out(crc_out));
    reg          v2 = 1'b0, sop2 = 1'b0, eop2 = 1'b0;
    reg  [5:0]   lb2 = 6'd32;
    reg  [255:0] d2 = 256'd0;
    reg  [31:0]  fcs2 = 32'd0;
    always @(posedge clk) if (adv) begin
        v2 <= v1;
        sop2 <= sop1;
        eop2 <= eop1;
        lb2 <= lb1;
        d2 <= d1;
        fcs2 <= ~crc_out ^ (err1 ? 32'hFFFF_FFFF : 32'd0);
    end

    // ------------------------------------------------------------------
    // Builder: words -> 66-bit blocks -> groups of four
    // ------------------------------------------------------------------
    // Every word turns into blocks that are appended to a queue: the S block before a frame's first word, the word's
    // full 8-byte blocks, and after the final word (extended by the FCS to tb = lb + 4 bytes, up to 36) its T block
    // with the remaining tb mod 8 bytes and the inter-frame gap: one idle block, two when the T block itself has
    // fewer than four idle bytes, so a gap is at least 12 bytes. Four blocks leave per cycle as a group; a frame can
    // start in any lane. Between frames a group is completed with idle blocks; inside a frame the queue always holds
    // four blocks as long as the input delivers a word per cycle (fw sources do: frames are stored before they go).
    // A 64-byte frame takes 11 blocks (2.75 cycles), a 1518-byte frame 193.
    localparam QN = 16;                              // queue capacity in blocks
    reg  [66*QN-1:0] q = {QN{IDLE}};
    reg  [4:0]   qc = 5'd0;                          // blocks in the queue
    reg          qopen = 1'b0;                       // the queue holds an unfinished frame (no T block yet)
    reg  [31:0]  cnt_f = 32'd0, cnt_p = 32'd0;
    reg          cur_pz = 1'b0;                      // the frame being built is a PAUSE frame
    wire         free = !gv || gpop;
    wire         emit4 = free && (qc >= 5'd4);
    wire         emitp = free && !emit4 && !qopen && (qc != 5'd0);   // between frames: the rest plus idles
    wire [4:0]   qrest = emit4 ? qc - 5'd4 : emitp ? 5'd0 : qc;
    assign adv = (qrest <= QN - 7);                  // room for the largest word (4 data + T + 2 idle blocks)
    reg  [287:0] ext;                                // final word with FCS appended (36 bytes)
    reg  [5:0]   tb;                                 // valid bytes of ext (lb + 4 for the final word, else 32)
    integer      b;
    always_comb begin
        ext = {32'd0, d2};
        for (b = 0; b < 36; b = b + 1) begin                      // FCS only after the last payload byte of the final word
            if (eop2 && b >= lb2 && b < lb2 + 4) ext[8*b +: 8] = fcs2[8*(b - lb2) +: 8];
            else if (eop2 && b >= lb2) ext[8*b +: 8] = 8'd0;
        end
        tb = eop2 ? lb2 + 6'd4 : 6'd32;
    end
    // the blocks of the word in stage 2 (when it advances): nb of them, block j = nbk[66j +: 66]; position p = j - so
    // counts from the first block after an S block: data blocks below nfull, then T, then one or two idles
    wire [2:0]   nfull = tb[5:3] > 3'd4 ? 3'd4 : tb[5:3];          // full data blocks (tb 32..36 -> 4)
    wire [3:0]   tn = {1'b0, tb[2:0]};                             // bytes in the T block
    wire [2:0]   so = sop2 ? 3'd1 : 3'd0;
    wire [3:0]   nb = so + nfull + (eop2 ? ((tn > 4'd3) ? 4'd3 : 4'd2) : 4'd0);
    wire [65:0]  tblk = mkblk(ext[64*nfull +: 64], tn, 1'b1);
    wire [66*7-1:0] nbk;
    genvar gj;
    generate for (gj = 0; gj < 7; gj = gj + 1) begin : nbsel
        wire [2:0] pp = gj[2:0] - so;                                  // position after the S block
        assign nbk[66*gj +: 66] = (sop2 && gj == 0) ? SBLK :
                                  (pp < nfull)       ? {2'b01, ext[64*pp +: 64]} :
                                  (pp == nfull)      ? tblk : IDLE;
    end endgenerate
    wire         app = adv && v2;                    // stage 2 holds a word that moves into the queue this cycle
    // queue after this cycle: slot j takes the old slot j+4 (emit4), nothing (emitp) or itself, unless the append
    // writes it (slots qrest .. qrest+nb-1 get the new blocks)
    wire [66*QN-1:0] qs;
    generate for (gj = 0; gj < QN; gj = gj + 1) begin : qsel
        wire [65:0] kept = emit4 ? ((gj + 4 < QN) ? q[66*((gj + 4) % QN) +: 66] : IDLE) : emitp ? IDLE : q[66*gj +: 66];
        wire [4:0]  k = gj[4:0] - qrest;
        assign qs[66*gj +: 66] = (app && gj >= qrest && k < {1'b0, nb}) ? nbk[66*k[2:0] +: 66] : kept;
    end endgenerate
    reg [2:0] sync_clr = 3'd0;
    always @(posedge clk) begin
        sync_clr <= {sync_clr[1:0], clr};
        if (gpop) gv <= 1'b0;
        if (emit4 || emitp) begin
            gv <= 1'b1;
            gd <= emit4 ? q[66*4-1:0] : (qc == 5'd1) ? {IDLE, IDLE, IDLE, q[65:0]} : (qc == 5'd2) ? {IDLE, IDLE, q[131:0]} : {IDLE, q[197:0]};
        end
        q <= qs;
        qc <= qrest + (app ? {1'b0, nb} : 5'd0);
        if (app) begin
            if (sop2) begin
                qopen <= !eop2;
                // a PAUSE frame: ethertype 0x8808 and the reserved multicast destination 01:80:C2:00:00:01
                cur_pz <= (d2[8*12 +: 16] == 16'h0888) && (d2[47:0] == 48'h0100_00C2_8001);
            end
            if (eop2) begin
                qopen <= 1'b0;
                if (sop2 ? ((d2[8*12 +: 16] == 16'h0888) && (d2[47:0] == 48'h0100_00C2_8001)) : cur_pz) cnt_p <= cnt_p + 32'd1;
                else cnt_f <= cnt_f + 32'd1;
            end
        end
        if (sync_clr[1] ^ sync_clr[2]) begin
            cnt_f <= 32'd0;
            cnt_p <= 32'd0;
        end
    end
    assign n_frames = cnt_f;
    assign n_pause = cnt_p;
    assign dbg = {hold_q, 3'd0, qc, gv, inframe, pz_act, pz_pend, blocked, holding, qopen, 1'b0};
endmodule
