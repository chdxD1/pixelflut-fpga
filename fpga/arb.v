// SPDX-License-Identifier: MIT
// ====================================================================================================================
// arb.v - fw_arb: two frame-word streams (with descriptors) onto one, strict priority, frame-atomic.
//
// Stream convention ("fw" stream, used between all blocks of the datapath):
//     v     word valid                 sop/eop  first / last word of a frame
//     err   frame is bad (valid with eop; the transmitter then inverts the FCS so the far end drops it)
//     lb    valid bytes in the last word, 1..32 (32 for every other word)
//     d     256-bit word, byte i at bits [8i+7:8i] = first on the wire
//     desc  199-bit frame descriptor, stable from sop to eop (unused in this design, tied to 0)
//     rdy   back-pressure from the consumer: a word is transferred when v && rdy
//
// Used in pxcore.v: TCP segments (source 0) and ARP / NDP / size replies (source 1) on the way to tx_mac.
// Arbitration happens only between frames: once a frame has started the arbiter stays with its source until eop.
// Between frames source 1 wins whenever it has a word.
// ====================================================================================================================
module fw_arb (
    input  wire         clk,
    // ---- source 0 (low priority) ----
    input  wire         v0, sop0, eop0, err0,
    input  wire [5:0]   lb0,
    input  wire [255:0] d0,
    input  wire [198:0] desc0,
    output wire         rdy0,
    // ---- source 1 (high priority) ----
    input  wire         v1, sop1, eop1, err1,
    input  wire [5:0]   lb1,
    input  wire [255:0] d1,
    input  wire [198:0] desc1,
    output wire         rdy1,
    // ---- merged output ----
    output wire         ov, osop, oeop, oerr,
    output wire [5:0]   olb,
    output wire [255:0] od,
    output wire [198:0] odesc,
    input  wire         ordy
);
    reg sel = 1'b0, busy = 1'b0;                // sel: source of the frame in progress; busy: a frame is in progress

    // between frames: source 1 if it has something, else source 0
    wire pick1 = busy ? sel : v1;
    wire pick0 = busy ? !sel : (!v1 && v0);

    assign ov    = pick1 ? v1 : (pick0 ? v0 : 1'b0);
    assign osop  = pick1 ? sop1  : sop0;
    assign oeop  = pick1 ? eop1  : eop0;
    assign oerr  = pick1 ? err1  : err0;
    assign olb   = pick1 ? lb1   : lb0;
    assign od    = pick1 ? d1    : d0;
    assign odesc = pick1 ? desc1 : desc0;
    assign rdy1  = pick1 && ordy;
    assign rdy0  = pick0 && ordy;

    // lock onto the chosen source with the first transferred word, release with the eop word
    always @(posedge clk) if (ov && ordy) begin
        if (!busy) begin
            busy <= !oeop;                      // a single-word frame does not lock
            sel  <= pick1;
        end
        else if (oeop) busy <= 1'b0;
    end
endmodule
