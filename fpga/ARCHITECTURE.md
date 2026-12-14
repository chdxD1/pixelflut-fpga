# Architecture

The card is a Pixelflut **server**. Pixels arrive on the QSFP port (40GBASE-R). The FPGA writes each one into a
canvas in its block RAM and copies that canvas, over and over, through the PCIe link into a framebuffer in host
memory. The `pxfpga` driver owns that memory and presents it as a V4L2 capture device. The ConnectX-4 Lx on the card
is not used.

```mermaid
flowchart LR
  subgraph rclk["QSFP RX clock (161 MHz)"]
    PCSRX["pcs_rx_lane x4<br/>pcs_rx_align"] --> RXMAC[rx_mac]
    RXMAC --> PXRX["pxrx<br/>classifier"]
    RXMAC --> TF{"TCP to<br/>my MAC?"}
    PXRX -- "pixel" --> CW["canvas write port<br/>1 pixel per clock"]
  end
  subgraph tclk["QSFP TX clock (161 MHz)"]
    TF -- "fw_fifo" --> TCP["tcpeng<br/>32 connections"]
    PXRX -- "reply request FIFO" --> PXTX["pxtx<br/>ARP / NA / size"]
    TCP -- "fw_fifo<br/>(store and forward)" --> ARB[fw_arb]
    PXTX --> ARB --> TXMAC[tx_mac] --> PCSTX[pcs_tx]
    SCAN["canvas scan<br/>1 pixel per clock"]
  end
  RAM[("canvas RAM<br/>1920 x 1080 x 24 bit")]
  CW --> RAM --> SCAN
  TCP -- "pixel FIFO" --> CW
  subgraph cclk["PCIe application clock (250 MHz)"]
    MST["burst master<br/>256-byte writes"] --> TXS["PCIe hard IP<br/>TXS port"]
  end
  SCAN -- "FIFO" --> MST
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
| `pcs40.v`, `mac40.v`, `crc32_256.v` | PCS and MAC | lane clocks | soft 40GBASE-R PCS (64b/66b, alignment markers) and MAC (FCS, PAUSE), frames as 256-bit words |
| `pxrx.v` | `pxrx` | RX | registers the first 128 bytes of each frame, classifies, emits one pixel or one reply request |
| `pxtx.v` | `pxtx` | TX | builds ARP replies, neighbour advertisements and size responses, ICMPv6 checksum included |
| `tcpeng.v` | `tcpeng` | TX | TCP server: connection slots, in-order receive, ASCII command parser, replies |
| `canvas.v` | `canvas_ram`, `canvas` | RX, TX, PCIe | the canvas in block RAM, write arbitration, clear, scan-out, read-back and PCIe burst master |
| `fbwr.v` | `px_idx`, `px_in`, `fbwr` | | pixel index computation and pixel FIFO (used by both back ends); `fbwr` is the alternative direct back end |
| `pxcore.v` | `pxcore` | all three | the modules above wired together, the test pixel generator (also the unit under test of `sim/tb_chain.v`) |
| `pixelflut.v` | top level | | transceivers, PCS, MACs, `pxcore`, Platform Designer system |
| `pixelflut_sys.tcl` | | | PCIe endpoint, registers (the register map is in its header), I2C, transceiver IP |

## Canvas and PCIe

A pixel (x, y) is word number `x + y * width`, both in the canvas RAM and in the host framebuffer. The framebuffer is
8 MiB in eight 1 MiB chunks. The canvas holds at most 2073600 pixels (1920 x 1080). The driver allocates the chunks
and writes their bus addresses into a table on the card.

**The canvas back end (default).** The canvas stores 24 bits per pixel, addressed by the pixel's word number.
24 bits match no M20K word width, and an M20K has too few byte-enable lanes to share words between pixels. So each
pixel is split over two RAMs with the same address: 20 bits in blocks used as 1024 x 20, 4 bits in blocks used as
8192 x 2. Together that is 2533 M20K blocks, almost all the device has. Both RAMs are built from 64 `altsyncram`
blocks of 32768 pixels with registered fan-out and a pipelined output multiplexer.

- Writing costs one RAM write in the receive clock: 161 million pixels per second in any order. A 40 GbE link
  delivers at most 59.5 million minimum-size frames per second, so no pixel is ever dropped for lack of capacity,
  and the last write to a position wins.
- Pixels from the TCP engine wait in a small FIFO and use the write cycles the receive path leaves free.
- The scan-out reads one pixel per clock. A `PX x y` read-back from the TCP engine takes one of those read cycles.
  A read-back can return the colour from before a write that is still on its way.
- The scan-out expands the pixels to the bytes B, G, R, 0 (V4L2 `XBGR32`), packs four into a 128-bit word and hands
  the words through a FIFO to the PCIe clock. There a burst master writes them in 256-byte bursts to the hard IP's
  TXS port (Avalon-MM, 64-bit addresses), so each burst is one memory write TLP.
- The scan covers the canvas about 77 times per second (640 MB/s), whatever the pixel traffic looks like.

**The direct back end** (`pxcore` parameter `CANVAS = 0`, `fbwr.v`). No canvas on the card: every pixel is written
to the host as it arrives, with exact 24-bit colour. Pixels of one 64-byte line that arrive in order are combined
into one write. The TXS port takes about nine clocks per write, so scattered pixels saturate at 27.8 million per
second (measured), below the line rate; rows in order reach 161 million per second. A pixel that finds the FIFO in
front of the writer full is dropped and counted.

**Test pixel generator** (register 0x5F0, `pixelflut.py --testgen`). Produces scattered or row-ordered pixels at up
to 161 million per second in the receive clock, to measure the back end without a 40G traffic source.

## TCP engine limits

- 32 connections, held in registers. A new SYN takes a free slot, or evicts one round-robin when none is free.
- In-order data only. An out-of-order segment gets a duplicate ACK and is dropped.
- Responses are sent once, with the ACK of the segment that asked. They are not retransmitted. At most 256 bytes of
  responses per segment.
- One byte of payload per clock for all connections together, about 160 MB/s.
- The advertised receive window is 4096 bytes per connection, so that all connections together cannot overrun the
  128 KB frame FIFO in front of the engine.
- `PX x y` (read) is answered from the canvas; a position outside the canvas gets no answer. With the direct back
  end every pixel reads `000000`.

## Simulation

`sim/run.sh [px|tx|fbwr|canvas|tcp|chain]` runs the iverilog testbenches.

| bench | checks |
|---|---|
| `tb_px` | `pxrx` with crafted frames: pixel fields, reply requests, prefix check |
| `tb_tx` | `pxtx` frames byte by byte, ICMPv6 checksums |
| `tb_fbwr` | direct back end: pixel streams from two clocks into a host memory model with scattered chunks and random wait states |
| `tb_canvas` | canvas back end: scattered and back-to-back pixels from both sources, the scanned-out framebuffer compared with a reference, burst rules, read-back, clear |
| `tb_tcp` | `tcpeng` against a scripted client (`sim/tcp_gen.py`): handshake, split commands, duplicate ACK, bad FCS, FIN, RST, checksums, IPv4 and IPv6 |
| `tb_chain` | all protocols through PCS and MAC in both directions into `pxcore` (direct back end), framebuffer contents and replies checked |
