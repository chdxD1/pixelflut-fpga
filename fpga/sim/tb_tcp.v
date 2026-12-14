// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
// tcpeng against a scripted client: sim/tcp_gen.py writes the client's frames (sim/tcp_in.txt), this bench plays
// them, records reply frames and pixels (sim/tcp_out.txt), and tcp_gen.py check verifies headers, checksums,
// sequence numbers, payloads and the pixel list.
module tb_tcp;
    reg clk = 0;
    always #3 clk = ~clk;
    reg          iv = 0, isop = 0, ieop = 0, ierr = 0;
    reg  [5:0]   ilb = 0;
    reg  [255:0] id = 0;
    wire         irdy, ov, osop, oeop;
    wire [2:0]   px_v;
    wire [5:0]   olb;
    wire [255:0] od;
    wire [47:0]  px_x, px_y;
    wire [71:0]  px_rgb;
    integer      l;
    wire [31:0]  n_syn, n_px, n_bytes;
    // canvas model: a read inside 1920 x 1080 is answered five clocks later with the colour {x, y, 0x5A}
    wire         rd_req;
    wire [15:0]  rd_x, rd_y;
    reg  [4:0]   rdp = 0;
    always @(posedge clk) rdp <= {rdp[3:0], rd_req && rd_x < 1920 && rd_y < 1080};
    // +hold: the pixel FIFO behind the engine asks it to wait at random (a quarter of the time, in runs)
    reg          hold = 0;
    always @(posedge clk) if ($test$plusargs("hold")) hold <= hold ? ($random & 3) != 0 : ($random & 15) == 0;
    tcpeng dut (.rx_free(17'd60000), .px_hold(hold), .clk(clk),
                .clr(1'b0), .en(1'b1), .my_mac(48'h02CA7A000002), .my_ip4({8'd10, 8'd0, 8'd0, 8'd1}),
                .my_ip6(128'h2001_0db8_0000_0000_0000_0000_0000_0001), .port(16'd1234), .width(16'd1920), .height(16'd1080),
                .iv(iv), .isop(isop), .ieop(ieop), .ierr(ierr), .ilb(ilb), .id(id), .irdy(irdy),
                .ov(ov), .osop(osop), .oeop(oeop), .olb(olb), .od(od),
                .px_v(px_v), .px_x(px_x), .px_y(px_y), .px_rgb(px_rgb), .rd_req(rd_req), .rd_x(rd_x), .rd_y(rd_y), .rd_v(rdp[4]), .rd_rgb({rd_x[7:0], rd_y[7:0], 8'h5A}), .n_syn(n_syn), .n_px(n_px), .n_bytes(n_bytes));
    integer fi, fo, r, len, err, pos, m, k, b;
    reg [7:0] ofr [0:2047];                     // reply frame being collected
    integer on = 0;
    reg [7:0] fr [0:2047];
    always @(posedge clk) begin
        for (l = 0; l < 3; l = l + 1) if (px_v[l]) $fwrite(fo, "P %0d %0d %06x\n", px_x[16*l +: 16], px_y[16*l +: 16], px_rgb[24*l +: 24]);
        if (ov) begin                           // a reply frame is written when it is complete: pixels come out meanwhile
            if (osop) on = 0;
            for (k = 0; k < olb; k = k + 1) begin ofr[on] = od[8*k +: 8]; on = on + 1; end
            if (oeop) begin
                $fwrite(fo, "F ");
                for (k = 0; k < on; k = k + 1) $fwrite(fo, "%02x", ofr[k]);
                $fwrite(fo, "\n");
            end
        end
    end
    integer quiet = 0;
    always @(posedge clk) quiet <= (ov || px_v != 0 || iv || hold) ? (hold ? quiet : 0) : quiet + 1;
    initial begin
        fi = $fopen("sim/tcp_in.txt", "r");
        fo = $fopen("sim/tcp_out.txt", "w");
        repeat (10) @(posedge clk);
        while ($fscanf(fi, "%d %d", err, len) == 2) begin
            for (m = 0; m < len; m = m + 1) begin r = $fscanf(fi, "%h", b); fr[m] = b; end
            pos = 0;
            while (pos < len) begin
                @(negedge clk);
                iv = 1; isop = (pos == 0); ieop = (len - pos <= 32); ilb = ieop ? len - pos : 32; ierr = ieop && err;
                for (m = 0; m < 32; m = m + 1) id[8*m +: 8] = (pos + m < len) ? fr[pos + m] : 8'h00;
                @(posedge clk);
                while (!irdy) @(posedge clk);
                pos = pos + 32;
            end
            @(negedge clk); iv = 0;
        end
        while (quiet < 10000) @(posedge clk);  // the engine buffers frames: wait until nothing has come out for a while
        $fclose(fo);
        $display("tb_tcp: played in %0d clocks, syn %0d px %0d bytes %0d", $time / 6 - 10010, n_syn, n_px, n_bytes);
        $finish;
    end
endmodule
