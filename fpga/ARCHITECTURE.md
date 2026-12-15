# Architecture

The card is a Pixelflut **server**. Pixels arrive on the QSFP port (40GBASE-R). The FPGA writes each one into a
canvas in the card's DDR4 memory and copies that canvas, over and over, through the PCIe link into a framebuffer in
host memory. The `pxfpga` driver owns that memory and presents it as a V4L2 capture device. The ConnectX-4 Lx on the
card and the second DDR4 channel are not used.

```mermaid
flowchart LR
  subgraph rclk["QSFP RX clock (161 MHz)"]
    PCSRX["pcs_rx_lane x4<br/>pcs_rx_align"] --> RXMAC[rx_mac]
    RXMAC --> PXRX["pxrx<br/>classifier"]
    RXMAC --> TF{"TCP to<br/>my MAC?"}
  end
  subgraph tclk["QSFP TX clock (161 MHz)"]
    TF -- "fw_fifo<br/>2 MB" --> TCP["tcpeng<br/>4096 connections"]
    PXRX -- "reply request FIFO" --> PXTX["pxtx<br/>ARP / NA / size"]
    TCP -- "fw_fifo<br/>(store and forward)" --> ARB[fw_arb]
    PXTX --> ARB --> TXMAC[tx_mac] --> PCSTX[pcs_tx]
  end
  subgraph uclk["DDR4 user clock (267 MHz)"]
    CV["canvas_ddr<br/>request multiplexer"]
  end
  PXRX -- "pixel FIFO" --> CV
  TCP -- "pixel FIFO" --> CV
  CV <--> EMIF["hard memory<br/>controller"] <--> DDR[("DDR4<br/>16 pixels per word")]
  subgraph cclk["PCIe application clock (250 MHz)"]
    MST["canvas_pcie<br/>256-byte writes"] --> TXS["PCIe hard IP<br/>TXS port"]
  end
  CV -- "scan FIFO" --> MST
  TXS -- "memory writes" --> HOST["host framebuffer<br/>8 x 1 MiB DMA chunks"]
  HOST --> V4L2["pxfpga driver<br/>/dev/videoN, 60 fps"]
```

## Protocols

| protocol | handled in | trigger | pixel | answer |
|---|---|---|---|---|
| pixelflut-v6 | `pxrx` | any IPv6 packet whose destination is inside the pixel prefix (not the card's own address, not NDP) | destination address bytes 8-9 = x, 10-11 = y, 12 / 13 / 14 = R / G / B | none |
| pingxelflut | `pxrx` | ICMPv6 echo request to the card's address, first payload byte `0xCC` | payload: x (16 bit), y (16 bit), R, G, B | none |
| pingxelflut size | `pxrx`, `pxtx` | the same with first payload byte `0xAA` | | echo reply with `0xBB`, width, height |
| ARP | `pxrx`, `pxtx` | request for the card's IPv4 address | | ARP reply |
| NDP | `pxrx`, `pxtx` | neighbour solicitation for the card's address, in on-link mode also for any address inside the pixel prefix (not duplicate address detection) | | neighbour advertisement |
| Pixelflut TCP | `tcpeng` | TCP to the card's IPv4 or IPv6 address and port | `PX x y rrggbb`, `PX x y rrggbbaa`, `PX x y gg` | `PX x y` reads the pixel from the canvas, `SIZE`, `HELP` |

The address layout of pixelflut-v6 is the one of the reference server
([sbernauer/pixelflut-v6](https://github.com/sbernauer/pixelflut-v6), `dpdk-server/pixelflut-v6-server.c`). The
reference server paints from every IPv6 packet and answers nothing. This design can do the same (prefix check off),
and it also answers ARP and NDP so that a client on the same link needs no router (on-link mode). In routed mode
the card answers NDP only for its own address and the pixel prefix is routed to that address.

## Modules

| file | module | clock | what it does |
|---|---|---|---|
| `pcs40.v`, `mac40.v`, `crc32_256.v` | PCS and MAC | lane clocks | soft 40GBASE-R PCS (64b/66b, alignment markers) and MAC (FCS, PAUSE), frames as 256-bit words; the transmitter starts a frame in any lane with a 12-byte minimum gap (a 64-byte frame takes 2.75 clocks), the receiver takes back-to-back minimum frames |
| `pxrx.v` | `pxrx` | RX | registers the first 128 bytes of each frame, classifies, emits one pixel or one reply request |
| `pxtx.v` | `pxtx` | TX | builds ARP replies, neighbour advertisements and size responses, ICMPv6 checksum included |
| `tcpeng.v` | `tcpeng` | TX | TCP server: connection table, in-order receive, a `PX` line per clock, replies |
| `pxin.v` | `px_idx`, `px_in` | source, DDR4 | pixel index computation, then a FIFO into the canvas's clock |
| `canvas_ddr.v` | `canvas_ddr`, `canvas_pcie` | DDR4, TX, PCIe | the canvas in DDR4: pixel writes, clear, read-back, paced scan-out, and the PCIe burst master |
| `pxcore.v` | `pxcore` | all three | the modules above wired together, the test pixel generator (also the unit under test of `sim/tb_chain.v`) |
| `pixelflut.v` | top level | | transceivers, PCS, MACs, `pxcore`, Platform Designer system |
| `pixelflut_sys.tcl` | | | PCIe endpoint, registers (the register map is in its header), I2C, transceiver IP, DDR4 interface (EMIF) |

## Canvas and PCIe

A pixel (x, y) is word number `x + y * width`, both in the canvas and in the host framebuffer. The framebuffer is
8 MiB in eight 1 MiB chunks. The canvas holds at most 2073600 pixels (1920 x 1080). The driver allocates the chunks
and writes their bus addresses into a table on the card.

The canvas lives in one of the card's two DDR4 channels (five 4 Gbit chips, 72 data lines wired, DDR4-2133), behind
the Arria 10 hard memory controller. One controller word is one memory burst of 576 bits. Its low 512 bits hold 16
pixels in the host's format (bytes B, G, R, 0 = V4L2 `XBGR32`), so pixel `p` is 32 bits at position `p % 16` of
word `p / 16`, and a memory word is exactly four 128-bit PCIe words.

- A pixel is one write to the controller with the four byte enables of its place in the word. The controller takes
  about 80 million such writes per second at random addresses. With the scan-out running, 75 million scattered
  pixels per second are written without loss (measured with the test generator). A 40 GbE link delivers at most
  59.5 million minimum-size frames per second. The last write to a position wins.
- Both pixel sources cross into the memory clock in FIFOs of 4096 pixels. A connectionless pixel that finds its FIFO
  full is dropped and counted; the TCP engine waits instead.
- The scan-out reads the canvas in bursts of 16 words, one burst every 440 memory clocks: 75 passes per second
  (621 MB/s over PCIe). Unpaced, the PCIe link would take four times as much and the reads would cost a quarter of
  the pixel write rate.
- The scan words go through a FIFO to the PCIe clock. There `canvas_pcie` writes them in 256-byte bursts to the hard
  IP's TXS port (Avalon-MM, 64-bit addresses), so each burst is one memory write TLP. The first word of a pass
  carries a flag through the FIFO, so the two sides cannot lose step.
- A `PX x y` read-back from the TCP engine is one single-word read. It can return the colour from before a write
  that is still on its way.
- The controller's ready signal only reaches a small output stage; requests that find it busy wait in a queue of
  two. Read data is registered once before anything looks at it.
- The memory powers up with random contents. The canvas is cleared once after calibration, and on request.

**Test pixel generator** (register 0x5F0, `pixelflut.py --testgen`). Produces scattered or row-ordered pixels at up
to 161 million per second in the receive clock, to measure the canvas without a 40G traffic source.

## TCP engine

- 4096 connections in a block RAM table: two entries per hash of the remote address and port. A SYN reuses its own
  entry, takes a free one, or replaces one of the two others at its index. FIN and RST free an entry; a connection
  that goes silent keeps its entry until it is replaced.
- In-order data only. An out-of-order segment gets a duplicate ACK and is dropped.
- The payload moves in 32-byte pieces through a 64-byte window, and one complete line leaves the window per clock.
  A five-stage decoder turns a `PX x y colour` line into a pixel. Every other line (pixel read, `SIZE`, `HELP`,
  anything unusual) goes to a byte-per-clock parser that also writes the response text.
- The unfinished line at the end of a segment is kept in the connection table.
- Measured: 60 million pixels per second (1.1 GB/s of text) without loss from a sender that is not the limit; a
  Linux client on the same machine reaches 40 million with all its cores busy.
- The receive FIFO in front of the engine holds 2 MB. Every ACK advertises an eighth of its free space (at most
  65535 bytes, at least two segments). Many busy connections can overbook it; frames it refuses are not acknowledged
  and are sent again.
- The engine stops taking lines while the pixel FIFO behind it is nearly full, so acknowledged pixels are never
  dropped.
- Responses are sent once, with the ACK of the segment that asked. They are not retransmitted. At most 256 bytes of
  responses per segment.
- `PX x y` (read) is answered from the canvas; a position outside the canvas gets no answer.

## Simulation

`sim/run.sh [px|tx|cddr|tcp|stress|chain]` runs the iverilog testbenches.

| bench | checks |
|---|---|
| `tb_px` | `pxrx` with crafted frames: pixel fields, reply requests, prefix check |
| `tb_tx` | `pxtx` frames byte by byte, ICMPv6 checksums |
| `tb_cddr` | `canvas_ddr` against a model of the memory controller (`sim/ddr_model.v`): scattered pixels from both sources, the scanned-out framebuffer compared with a reference, burst rules, read-back, clear |
| `tb_tcp` | `tcpeng` against a scripted client (`sim/tcp_gen.py`): handshake, split commands, duplicate ACK, bad FCS, FIN, RST, checksums, IPv4 and IPv6 |
| `tb_tcp` as `stress` | 8000 random lines in random segments (down to one byte, with TCP options) and 300 interleaved connections, pixels and ACKs compared with a reference parser |
| `tb_mac` | `tx_mac` -> PCS -> `rx_mac` loopback with per-lane skew: random frames and PAUSE frames, then 20000 minimum frames back to back, every byte checked |
| `tb_chain` | all protocols through PCS and MAC in both directions into `pxcore`, framebuffer contents and replies checked |
