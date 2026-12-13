# pixelflut-fpga

> [!CAUTION]
> A hobby project built with a lot of help from AI.

A [Pixelflut](https://github.com/defnull/pixelflut) **server** on a Microsoft Catapult v3 SmartNIC ("Longs Peak":
Intel Arria 10 GX 1150, one QSFP+ cage, PCIe Gen3). Pixels arrive on the 40 GbE port. The FPGA parses them at line
rate and paints them into a canvas in its block RAM. It copies that canvas about 77 times per second over PCIe into a
framebuffer in the host's memory. A small kernel driver presents that framebuffer as a V4L2 capture device with
1920 x 1080 pixels at 60 frames per second, so ffmpeg, OBS, GStreamer or VLC can show the canvas.

It speaks the IPv6 flavour of [sbernauer/pixelflut-v6](https://github.com/sbernauer/pixelflut-v6), where the pixel is
encoded in the destination address of a packet, and the classic TCP protocol of
[defnull/pixelflut](https://github.com/defnull/pixelflut).

| front | back |
|---|---|
| ![front of the card](docs/front.png) | ![back of the card](docs/back.png) |

The board itself (pinout, parts, first Quartus projects) is documented in
[tow3rs/catapult-v3-smartnic-re](https://github.com/tow3rs/catapult-v3-smartnic-re). The ConnectX-4 Lx that also sits
on the card is not used here.

## Protocols

| protocol | how a pixel is sent | notes |
|---|---|---|
| **pixelflut-v6** | any IPv6 packet to `<prefix>:XXXX:YYYY:RRGG:BB00` (for example `ping 2001:db8::64:c8:ff00:0` paints 100,200 red) | one packet, one pixel; nothing is answered |
| **pingxelflut** | ICMPv6 echo request to the card's address, payload `0xCC`, x, y, r, g, b | payload `0xAA` asks for the canvas size |
| **Pixelflut over TCP** | `PX x y rrggbb`, also `rrggbbaa` and `gg` | `SIZE`, `HELP`; `PX x y` answers `000000`; IPv4 and IPv6; 32 connections |
| **ARP** | | the card answers for its IPv4 address |
| **NDP** | | the card answers for its IPv6 address and, in on-link mode, for every address in the pixel prefix |

The pixel prefix reaches the card in one of two ways. In **on-link** mode the card answers neighbour solicitations
for the whole prefix, so a client on the same link needs no router: an on-link route to the prefix is enough. In
**routed** mode the card only answers for its own address, and the prefix is routed to that address like any other
subnet.

## How it works

```
QSFP 40GBASE-R -> PCS -> MAC -+-> classifier (pixelflut-v6, pingxelflut, ARP, NDP) --+--> canvas in block RAM
                              +-> TCP engine (PX / SIZE / HELP) ---------------------+    (2 M pixels, 1 write per clock)
                                        |                                                      |  scan-out, 77 passes/s
QSFP <- PCS <- MAC <- ARP replies, neighbour advertisements, TCP segments            PCIe memory writes (bus master)
                                                                                               |
                                              host: 8 MiB framebuffer (pxfpga driver) -> /dev/videoN, 60 fps
```

- The classifier looks at the first 128 bytes of every frame and produces at most one pixel or one reply. It runs
  at the 40G line rate.
- A pixel costs one write into the canvas RAM, 161 million per second in any order. A 40 GbE link delivers at most
  59.5 million packets per second, so no pixel is dropped, and the last write to a position wins.
- The canvas holds 20 bits per pixel (red 7, green 7, blue 6): that is what fits into the FPGA's block RAM for two
  million pixels. The lowest one or two bits of a colour are lost.
- The scan-out copies the canvas to the host in 256-byte PCIe writes, about 640 MB/s, whatever the pixel traffic
  looks like. The host sees a pixel at most 13 ms after it arrived.
- The TCP engine is small and honest about it: in-order data only, no retransmission of its own responses, one
  parser for all connections at about 160 MB/s. It is for cooperative clients on a local link.
- A second back end writes every pixel straight to the host instead (build parameter, exact 24-bit colour, no canvas
  on the card). It is limited to 27.8 million scattered pixels per second by the PCIe bridge.

More detail, the module list and the simulation benches: [fpga/ARCHITECTURE.md](fpga/ARCHITECTURE.md).

## Layout

| path | content | licence |
|---|---|---|
| `fpga/` | Verilog, Platform Designer script (register map in its header), pin and timing constraints, iverilog testbenches | MIT |
| `driver/` | `pxfpga` Linux kernel module: host framebuffer, V4L2 capture device, I2C adapters, FPGA temperature | GPL-2.0 |
| `tools/` | `pixelflut.py` (configuration and status), `build.sh`, `program.sh` | MIT |

## Build and load

Quartus Prime Standard 25.1 with an Arria 10 GX 1150 licence. The design is compiled for `10AX115N2F40E2SG`.

```
tools/build.sh                                   # Platform Designer system + full compile, about 20 minutes
tools/program.sh fpga/output_files/pixelflut.sof # JTAG load through the on-board FT232H with OpenOCD, PCI rescan
cd driver && make && sudo insmod pxfpga.ko       # program.sh loads driver/pxfpga.ko by itself when it exists
```

The load is volatile: after a power cycle the card is back on its factory image. The QSFP retimer also forgets its
setting and must be put back to the 40GBASE-R lane rate.

## Configure

```
sudo tools/pixelflut.py --retimer-rate 10.3125                 # once after every power cycle
sudo tools/pixelflut.py --mac 02:ca:7a:00:00:02 --ip4 10.0.0.1 --ip6 2001:db8::1 --prefix 2001:db8::/64 --protocols all
sudo tools/pixelflut.py                                        # status and counters
```

| option | meaning |
|---|---|
| `--mac` | the card's MAC address |
| `--ip4` | IPv4 address (ARP, TCP) |
| `--ip6 ADDR` | the card's own IPv6 address (NDP, TCP, pingxelflut) |
| `--prefix PREFIX/LEN` | the pixel prefix |
| `--prefix-mode onlink\|routed` | `onlink`: the card answers NDP for every address of the prefix. `routed`: it answers only for its own address and the prefix is routed to that address |
| `--protocols` | comma list of `arp`, `ndp`, `v6`, `ping`, `tcp`, or `all`, `none` (`arp` and `ndp` are one switch) |
| `--size WxH`, `--port N` | canvas size (at most 2097152 pixels), TCP port |
| `--prefix-check 0` | paint from every IPv6 packet, as the reference server does |
| `--canvas 0\|1`, `--clear-canvas`, `--snapshot FILE.ppm` | PCIe writes to the host off / on, black canvas, save the canvas |
| `--testgen MPIX[:rows]`, `--measure SECONDS` | built-in pixel generator (million pixels per second), pixel rates over a time |
| `--clear`, `--xreset` | clear the counters, reset the transceivers |

## Use

On the client (its port is `eth1` here), with the card configured as above:

```
ip addr add 10.0.0.9/24 dev eth1
ip -6 addr add fd00::9/64 dev eth1
ip -6 route add 2001:db8::/64 dev eth1           # on-link: the card answers NDP for every pixel address

ping -c1 2001:db8::64:c8:ff00:0                  # pixelflut-v6: x = 0x64, y = 0xc8, red
echo "PX 100 200 00ff00" | nc -q1 10.0.0.1 1234  # TCP
echo SIZE | nc -q1 2001:db8::1 1234
```

A client that floods should not resolve two million neighbours. Use the routed mode for that, with the card's
address outside the pixel prefix:

```
sudo tools/pixelflut.py --ip6 fd00::1 --prefix 2001:db8::/64 --prefix-mode routed     # on the host with the card
ip -6 route replace 2001:db8::/64 via fd00::1 dev eth1                                 # on the client
```

On the host with the card:

```
ffplay -f v4l2 -i /dev/video0                    # or OBS, GStreamer (v4l2src), VLC
ffmpeg -f v4l2 -i /dev/video0 -frames:v 1 canvas.png
```

## Status

Simulated (iverilog, `fpga/sim/run.sh`) and verified on the card with a ConnectX-3 Pro as client over a passive
QSFP+ cable:

| what | result |
|---|---|
| link | 40GBASE-R up and aligned, no CRC errors |
| ARP, NDP | answered for the card's addresses and, in on-link mode, for pixel addresses; routed mode answers only for the card's address |
| pixelflut-v6 | `ping` to pixel addresses; a full-screen image flooded in random order arrives bit-exact (after the 7/7/6-bit reduction) |
| real traffic | 11.6 million packets per second from kernel pktgen (all the client can send): 69.6 million packets, none lost |
| canvas capacity | built-in generator: 59.8 and 161 million scattered pixels per second written, none dropped (40 GbE delivers at most 59.5 million) |
| scan-out | 76.7 passes per second, 645 MB/s over PCIe Gen3 x4 |
| TCP | `nc` over IPv4 and IPv6 (`PX`, `SIZE`, `HELP`); a full-screen image over 16 connections at 8 million pixels per second |
| V4L2 | `v4l2-ctl` streams at 60.0 frames per second, `ffmpeg -f v4l2` reads frames (`XBGR32`) |
| timing | closed in all corners; 11 % of the ALMs, 84 % of the M20K blocks |

Not done or open:

- No traffic source here reaches 59.5 million packets per second, so the full line rate is shown by the built-in
  generator and by simulation, not by real traffic.
- `PX x y` over TCP does not read the canvas back.
- No VLAN tags for TCP, one optional 802.1Q tag for the other protocols.
- The board sensors on I2C bus 2 did not answer under this bitstream (the retimer on bus 1 does).

## Credits

- [sbernauer/pixelflut-v6](https://github.com/sbernauer/pixelflut-v6): the IPv6 protocol and its reference server.
- [defnull/pixelflut](https://github.com/defnull/pixelflut): Pixelflut and its TCP protocol.
- [tow3rs/catapult-v3-smartnic-re](https://github.com/tow3rs/catapult-v3-smartnic-re): the hardware documentation of the card.

No affiliation with Microsoft, Intel/Altera or NVIDIA/Mellanox. Use at your own risk.
