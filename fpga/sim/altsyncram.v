// SPDX-License-Identifier: MIT
// Behavioural stand-in for Altera's altsyncram as canvas.v uses it (simple dual port, two clocks, byte enables on
// the write port, registered read address and registered output), for iverilog simulations.
module altsyncram #(parameter operation_mode = "DUAL_PORT", width_a = 8, widthad_a = 4, numwords_a = 16, width_b = 8, widthad_b = 4, numwords_b = 16,
                    width_byteena_a = 1, byte_size = 8, address_reg_b = "CLOCK1", outdata_reg_b = "CLOCK1", ram_block_type = "AUTO",
                    intended_device_family = "", read_during_write_mode_mixed_ports = "DONT_CARE", power_up_uninitialized = "FALSE",
                    lpm_type = "altsyncram", maximum_depth = 0)
    (input wire clock0, clock1, wren_a, wren_b, rden_a, rden_b, aclr0, aclr1, addressstall_a, addressstall_b, byteena_b,
     input wire clocken0, clocken1, clocken2, clocken3, input wire [width_byteena_a-1:0] byteena_a,
     input wire [widthad_a-1:0] address_a, input wire [width_a-1:0] data_a, input wire [widthad_b-1:0] address_b, input wire [width_b-1:0] data_b,
     output wire [width_a-1:0] q_a, output reg [width_b-1:0] q_b, output wire [2:0] eccstatus);
    reg [width_a-1:0] mem [0:numwords_a-1];
    reg [widthad_b-1:0] ab = 0;
    integer i, k;
    initial begin q_b = 0; for (i = 0; i < numwords_a; i = i + 1) mem[i] = 0; end
    always @(posedge clock0) if (wren_a) begin
        if (width_byteena_a == 1) begin if (byteena_a[0]) mem[address_a] <= data_a; end      // no byte lanes: the whole word
        else for (k = 0; k < width_byteena_a; k = k + 1) if (byteena_a[k]) mem[address_a][byte_size*k +: byte_size] <= data_a[byte_size*k +: byte_size];
    end
    always @(posedge clock1) begin ab <= address_b; q_b <= mem[ab]; end
    assign q_a = 0; assign eccstatus = 0;
endmodule
