// SPDX-License-Identifier: MIT
// =====================================================================================================================
// pxlib.v - small building blocks: a simple dual-port RAM and a small single-clock FIFO
// =====================================================================================================================

// ---------------------------------------------------------------------------------------------------------------------
// ram_sdp - simple dual-port RAM, one clock, registered read with enable (block RAM)
// ---------------------------------------------------------------------------------------------------------------------
module ram_sdp #(parameter DW = 8, parameter AW = 7) (
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] wa,
    input  wire [DW-1:0] wd,
    input  wire          re,
    input  wire [AW-1:0] ra,
    output reg  [DW-1:0] q = {DW{1'b0}}
);
    reg [DW-1:0] mem [0:(1<<AW)-1];
    integer i;
    initial for (i = 0; i < (1 << AW); i = i + 1) mem[i] = {DW{1'b0}};
    always @(posedge clk) begin
        if (we) mem[wa] <= wd;
        if (re) q <= mem[ra];
    end
endmodule

// ---------------------------------------------------------------------------------------------------------------------
// fifo_ft - small single-clock FIFO with a registered head (v, q); pop takes the head
// ---------------------------------------------------------------------------------------------------------------------
module fifo_ft #(parameter DW = 8, parameter AW = 5) (
    input  wire          clk,
    input  wire          clr,
    input  wire          wr,
    input  wire [DW-1:0] wd,
    output wire [AW:0]   used,                  // words held, the head included
    output reg           v = 1'b0,
    output reg  [DW-1:0] q = {DW{1'b0}},
    input  wire          pop
);
    (* ramstyle = "MLAB, no_rw_check" *) reg [DW-1:0] mem [0:(1<<AW)-1];
    reg  [AW:0] wp = 0, rp = 0;
    wire [AW:0] cnt = wp - rp;
    wire        load = (!v || pop) && (cnt != 0);
    assign used = cnt + {{AW{1'b0}}, v};
    always @(posedge clk) begin
        if (wr) begin
            mem[wp[AW-1:0]] <= wd;
            wp <= wp + 1'b1;
        end
        if (load) begin
            q <= mem[rp[AW-1:0]];
            rp <= rp + 1'b1;
            v <= 1'b1;
        end else if (pop)
            v <= 1'b0;
        if (clr) begin
            wp <= 0;
            rp <= 0;
            v <= 1'b0;
        end
    end
endmodule
