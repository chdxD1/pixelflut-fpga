// SPDX-License-Identifier: MIT
// Behavioural stand-in for Altera's dcfifo (show-ahead mode only) for iverilog simulations.
module dcfifo #(parameter lpm_width = 8, lpm_numwords = 16, lpm_widthu = 4, lpm_showahead = "ON", lpm_hint = "", add_ram_output_register = "OFF", intended_device_family = "",
                overflow_checking = "ON", underflow_checking = "ON", rdsync_delaypipe = 4, wrsync_delaypipe = 4, use_eab = "ON")
    (input wire [lpm_width-1:0] data, input wire wrreq, wrclk, rdreq, rdclk, aclr,
     output wire [lpm_width-1:0] q, output wire rdempty, wrfull, rdfull, wrempty, output wire [lpm_widthu-1:0] rdusedw, wrusedw, output wire [1:0] eccstatus);
    reg [lpm_width-1:0] mem [0:lpm_numwords-1];
    integer wp = 0, rp = 0;
    wire [31:0] cnt = wp - rp;
    assign wrfull = (cnt >= lpm_numwords - 1);
    assign rdempty = (cnt == 0);
    assign rdfull = wrfull; assign wrempty = rdempty;
    assign rdusedw = cnt[lpm_widthu-1:0]; assign wrusedw = cnt[lpm_widthu-1:0];
    assign q = mem[rp % lpm_numwords];
    assign eccstatus = 2'b00;
    always @(posedge wrclk or posedge aclr) if (aclr) wp <= 0; else if (wrreq && !wrfull) begin mem[wp % lpm_numwords] <= data; wp <= wp + 1; end
    always @(posedge rdclk or posedge aclr) if (aclr) rp <= 0; else if (rdreq && !rdempty) rp <= rp + 1;
endmodule
