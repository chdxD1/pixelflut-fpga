#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Configuration utility for the Pixelflut FPGA (Catapult v3 "Longs Peak", PCI 1172:ca7a subsystem 1172:0020).

  sudo tools/pixelflut.py                                   # status: link, addresses, protocols, counters
  sudo tools/pixelflut.py --mac 02:ca:7a:00:00:02 --ip4 10.0.0.1 --ip6 2001:db8::1 --prefix 2001:db8::/64 --protocols all
  sudo tools/pixelflut.py --ip6 fd00::1 --prefix 2001:db8:f00::/64 --prefix-mode routed   # the prefix is routed to fd00::1
  sudo tools/pixelflut.py --protocols v6,ping,ndp           # any of: arp, ndp (one switch: arp = ndp), v6, ping, tcp; all; none
  sudo tools/pixelflut.py --size 1920x1080 --port 1234      # canvas size (at most 2073600 pixels), TCP port
  sudo tools/pixelflut.py --prefix-check 0                  # paint from every IPv6 packet, as the reference server does
  sudo tools/pixelflut.py --canvas 0                        # stop the PCIe writes into the host framebuffer (1 = write)
  sudo tools/pixelflut.py --retimer-rate 10.3125            # QSFP retimer to 40GBASE-R lane rate (after every power cycle)
  sudo tools/pixelflut.py --clear                           # clear the counters      --xreset   reset the transceivers
  sudo tools/pixelflut.py --clear-canvas                    # black canvas (needs the pxfpga driver)
  sudo tools/pixelflut.py --snapshot canvas.ppm             # save the canvas (needs the pxfpga driver)
  sudo tools/pixelflut.py --testgen 60 --measure 5          # built-in generator: 60 M scattered pixels/s, rates over 5 s
  sudo tools/pixelflut.py --testgen 20:rows                 # rows in order (a moving test picture); --testgen 0 = off

Addresses: --ip6 is the card's own address, --prefix the pixel prefix. A pixel is painted by any IPv6 packet to
<prefix>:XXXX:YYYY:RRGG:BB00 (x, y, r, g, b in the last 64 bits of the destination address, as in
https://github.com/sbernauer/pixelflut-v6). The card always answers neighbour solicitations for its own address and
ARP for --ip4. --prefix-mode decides how the pixel addresses reach it:
  onlink   the card answers neighbour solicitations for every address in the prefix, so the prefix sits directly on
           the link (client: ip -6 route add 2001:db8::/64 dev <port>); the card's address may lie inside it
  routed   the card is silent for the prefix; route it to the card's address
           (client or router: ip -6 route add 2001:db8:f00::/64 via fd00::1)
The classic TCP protocol (https://github.com/defnull/pixelflut: "PX x y rrggbb", "PX x y", "SIZE", "HELP") listens on --ip4
and the --ip6 address, --port. Register map: fpga/pixelflut_sys.tcl.
"""
import argparse, ctypes, glob, ipaddress, mmap, os, sys, time

SYSID = 0xCA7A0020
R = dict(magic=0x10, uptime=0x20, sysid=0x40, status=0x50, temp=0x180, i2c1=0x200,
         pxctl=0x500, maclo=0x510, machi=0x520, ip4=0x530, width=0x540, height=0x550, port=0x560, plen=0x570, ip6=0x580, pfx=0x740, tgen=0x5F0,
         pxv6=0x600, pxping=0x610, arp=0x620, nd=0x630, rxv6=0x640, rxoth=0x650, txrep=0x660, rqdrop=0x670, adrop=0x680, bdrop=0x690, ldrop=0x780,
         aoob=0x6A0, boob=0x6B0, bursts=0x6C0, pixels=0x6D0, fbdbg=0x6E0, tcpsyn=0x6F0, tcppx=0x700, tcpbytes=0x710, ttin=0x720, ttdrop=0x730,
         lctl=0x800, lstat=0x810, freq=0x820, am=0x860, bad=0x8A0, blk=0x8E0, align=0x920, amg=0x930, rxf=0x940, rxcrc=0x950,
         rxctrl=0x960, rxshort=0x970, fin=0x980, fdrop=0x990, flvl=0x9A0, fout=0x9B0, txf=0x9C0, txpz=0x9D0, txg=0x9E0)
PROTO = {"arp": 1, "ndp": 1, "v6": 2, "ping": 4, "tcp": 8}      # pxctl bits; [4] canvas writer, [5] prefix check, [6] NDP for the prefix (on-link mode), [8] counter clear toggle

def find_device():
    for d in glob.glob("/sys/bus/pci/devices/*"):
        try:
            ids = [int(open(f"{d}/{f}").read(), 16) for f in ("vendor", "device", "subsystem_device")]
        except OSError:
            continue
        if ids == [0x1172, 0xCA7A, 0x0020]: return d
    sys.exit("no Pixelflut FPGA found (PCI 1172:ca7a, subsystem device 0020): is the bitstream loaded?")

class Bar0:
    """32-bit register access: mmap of sysfs resource0 through a ctypes uint32 array, so that every access is one
    32-bit MMIO access (slicing the mmap would split a store into narrower ones)."""
    def __init__(self, d):
        start, end = (int(x, 16) for x in open(d + "/resource").readline().split()[:2])
        try:
            with open(d + "/enable", "w") as f: f.write("1")    # memory decoding after a rescan without a driver
        except OSError:
            pass
        self.fd = os.open(d + "/resource0", os.O_RDWR | os.O_SYNC)
        self.m = mmap.mmap(self.fd, end - start + 1, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
        self.words = (ctypes.c_uint32 * ((end - start + 1) // 4)).from_buffer(self.m)
    def rd(self, off): return self.words[off >> 2]
    def wr(self, off, val): self.words[off >> 2] = val & 0xFFFFFFFF

class I2C:
    """The Avalon I2C master of bus 1 (retimer, QSFP), polled, 100 kHz. Word registers: 0 TFR_CMD, 1 RX_DATA, 2 CTRL,
    4 ISR, 5 STATUS, 6 TFR_LVL, 7 RX_LVL, 8 SCL_LOW, 9 SCL_HIGH, 10 SDA_HOLD."""
    ERR = 0x1C                                                  # NACK, arbitration lost, RX overflow
    def __init__(self, bar, base, clk_hz=100_000_000):
        self.b, self.base = bar, base
        self.reg(2, 0); self.reg(8, clk_hz // 200_000); self.reg(9, clk_hz // 200_000); self.reg(10, clk_hz // 1_000_000 * 3)
        self.reg(4, self.ERR); self.reg(2, 1)
    def reg(self, idx, val=None):
        if val is None: return self.b.rd(self.base + 4 * idx)
        self.b.wr(self.base + 4 * idx, val)
    def xfer(self, addr, wbytes=b"", nread=0):
        while self.reg(7): self.reg(1)
        self.reg(4, self.ERR)
        if wbytes:
            self.reg(0, 0x200 | addr << 1)
            for i, x in enumerate(wbytes): self.reg(0, (0x100 if i == len(wbytes) - 1 and not nread else 0) | x)
        if nread:
            self.reg(0, 0x200 | addr << 1 | 1)
            for i in range(nread): self.reg(0, 0x100 if i == nread - 1 else 0)
        t0 = time.time()
        while self.reg(6) or (self.reg(5) & 1 and time.time() - t0 < 0.02):
            if time.time() - t0 > 0.2: raise OSError("I2C master stuck busy")
        isr = self.reg(4)
        if isr & self.ERR:
            self.reg(4, isr & self.ERR); raise OSError("I2C: no answer" if isr & 4 else "I2C error")
        return bytes(self.reg(1) & 0xFF for _ in range(self.reg(7)))

def retimer(b, rate):
    """DS250DF810 at 0x22: 0xFF = 0x03 selects all eight channels, 0x2F[7:4] = lane rate. Volatile: the chip is back
    at 25.78 Gb/s after a power cycle."""
    i2c = I2C(b, R["i2c1"])
    i2c.xfer(0x22, bytes([0xFF, 0x03]))
    v = i2c.xfer(0x22, bytes([0x2F]), 1)[0]
    new = (v & 0x0F) | {"10.3125": 0x00, "10.9375": 0x10, "12.5": 0x20}[rate]
    i2c.xfer(0x22, bytes([0x2F, new]))
    print(f"retimer 0x2F: 0x{v:02x} -> 0x{new:02x} ({rate} Gb/s, all channels)")

def mac_str(v): return ":".join(f"{(v >> (8 * k)) & 255:02x}" for k in range(5, -1, -1))

def backend(pst):
    """Back end of the bitstream from the status word: [31] canvas on the card, [30] in DDR4, [29] / [28] calibration ok / failed."""
    if not pst >> 31: return "direct writes"
    if not pst >> 30 & 1: return "canvas in block RAM"
    return "canvas in DDR4 (" + ("CALIBRATION FAILED" if pst >> 28 & 1 else "calibrated" if pst >> 29 & 1 else "not calibrated") + ")"


def status(b, dev):
    rd = b.rd
    st, al, ctl = rd(R["lstat"]), rd(R["align"]), rd(R["pxctl"])
    pst = rd(R["status"])
    ip6 = 0
    for k in range(4): ip6 = ip6 << 32 | rd(R["ip6"] + 16 * k)
    pfx = 0
    for k in range(4): pfx = pfx << 32 | rd(R["pfx"] + 16 * k)
    plen = rd(R["plen"]) & 255
    temp = (rd(R["temp"]) & 0x3FF) * 693 / 1024 - 265
    print(f"Pixelflut FPGA at {os.path.basename(dev)}: up {rd(R['uptime'])} s, PCIe Gen{pst & 3} x{pst >> 2 & 15}, {backend(pst)}, FPGA {temp:.0f} C, "
          f"driver {'pxfpga' if os.path.exists(dev + '/framebuffer') else 'not bound (no canvas memory)'}")
    print(f"  MAC {mac_str(rd(R['machi']) << 32 | rd(R['maclo']))}   IPv4 {ipaddress.IPv4Address(rd(R['ip4']))}   IPv6 {ipaddress.IPv6Address(ip6)}   "
          f"pixel prefix {ipaddress.ip_network((pfx >> (128 - plen) << (128 - plen), plen)) if plen else '::/0'} ({'on-link: NDP for the whole prefix' if ctl >> 6 & 1 else 'routed to the IPv6 address'})")
    on = lambda bit: "ON" if ctl >> bit & 1 else "off"
    print(f"  canvas {rd(R['width'])}x{rd(R['height'])}   ARP/NDP {on(0)}   pixelflut-v6 {on(1)}   pingxelflut {on(2)}   TCP {on(3)} (port {rd(R['port']) & 0xFFFF})   "
          f"canvas writer {on(4)}   prefix check {on(5)}")
    lm = al >> 24
    print(f"  QSFP: module {'present' if not st >> 31 & 1 else 'absent'}  pll {st >> 28 & 1}  tx_ready {st >> 24 & 15:04b}  rx lock-to-data {st >> 4 & 15:04b}  "
          f"block lock {st >> 8 & 15:04b}  ALIGNED {st >> 30 & 1}  lane map {[(lm >> (2 * k)) & 3 for k in range(4)]}  alignment losses {al & 0xFFFFFF}")
    print("  lanes: " + "   ".join(f"{k}: {rd(R['freq'] + 16 * k) / 1e6:.3f} MHz, {rd(R['bad'] + 16 * k)} bad headers" for k in range(4)))
    print(f"  rx_mac: frames {rd(R['rxf'])}  crc errors {rd(R['rxcrc'])}  pause/control {rd(R['rxctrl'])}  runts {rd(R['rxshort'])}   "
          f"tx_mac: frames {rd(R['txf'])}")
    print(f"  seen: IPv6 frames {rd(R['rxv6'])}  other {rd(R['rxoth'])}   pixels: pixelflut-v6 {rd(R['pxv6'])}  pingxelflut {rd(R['pxping'])}  TCP {rd(R['tcppx'])}")
    print(f"  answered: ARP {rd(R['arp'])}  neighbour solicitations {rd(R['nd'])}   replies sent {rd(R['txrep'])}  requests dropped {rd(R['rqdrop'])}")
    print(f"  TCP: connections {rd(R['tcpsyn'])}  payload bytes {rd(R['tcpbytes'])}  frames in {rd(R['fin'])} (dropped {rd(R['fdrop'])}, queued words {rd(R['flvl'])})  "
          f"replies {rd(R['ttin'])} (dropped {rd(R['ttdrop'])})")
    tg = rd(R["tgen"])
    if tg & 0x1FF: print(f"  TEST GENERATOR ON: {(tg & 0x1FF) * rd(R['freq']) / 256e6:.1f} M pixels/s, {'rows in order' if tg >> 16 & 1 else 'scattered'}")
    px, bu = rd(R["pixels"]), rd(R["bursts"])
    ldrop = f", {rd(R['ldrop'])} at a full region log" if pst >> 24 & 15 >= 1 else ""     # register map revision 1: canvas behind region logs
    if pst >> 31:
        print(f"  canvas on the card: pixels written {px}   scan-out passes {rd(R['fbdbg'])} ({bu} PCIe writes)   pixels dropped (FIFO full): {rd(R['adrop'])} connectionless, {rd(R['bdrop'])} TCP{ldrop}   "
              f"outside the canvas: {rd(R['aoob'])} / {rd(R['boob'])}")
    else:
        print(f"  direct writer: pixels {px} in {bu} PCIe writes ({px / bu if bu else 0:.1f} per write)   dropped (PCIe busy): {rd(R['adrop'])} connectionless, "
              f"{rd(R['bdrop'])} TCP   outside the canvas: {rd(R['aoob'])} / {rd(R['boob'])}")

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mac"); ap.add_argument("--ip4"); ap.add_argument("--ip6", help="the card's own IPv6 address")
    ap.add_argument("--prefix", help="pixel prefix PREFIX/LEN"); ap.add_argument("--prefix-mode", choices=("onlink", "routed"))
    ap.add_argument("--protocols", help="comma list of arp, ndp, v6, ping, tcp | all | none")
    ap.add_argument("--size", help="WxH"); ap.add_argument("--port", type=int)
    ap.add_argument("--prefix-check", type=int, choices=(0, 1)); ap.add_argument("--canvas", type=int, choices=(0, 1))
    ap.add_argument("--retimer-rate", choices=("10.3125", "10.9375", "12.5"))
    ap.add_argument("--clear", action="store_true"); ap.add_argument("--xreset", action="store_true")
    ap.add_argument("--testgen", metavar="MPIX[:rows]", help="test pixel generator, million pixels per second (0 = off, at most 161)")
    ap.add_argument("--measure", type=float, metavar="SECONDS", help="print pixel rates over this time")
    ap.add_argument("--clear-canvas", action="store_true"); ap.add_argument("--snapshot", metavar="FILE.ppm")
    a = ap.parse_args()
    dev = find_device(); b = Bar0(dev)
    if b.rd(R["magic"]) != 0xCA7A0001 or b.rd(R["sysid"]) != SYSID:
        sys.exit(f"unexpected bitstream: magic 0x{b.rd(R['magic']):08x} sysid 0x{b.rd(R['sysid']):08x}")
    ctl = b.rd(R["pxctl"]); first = (b.rd(R["machi"]) == 0 and b.rd(R["maclo"]) == 0)
    if a.retimer_rate: retimer(b, a.retimer_rate)
    if a.mac:
        m = int(a.mac.replace(":", ""), 16); b.wr(R["maclo"], m & 0xFFFFFFFF); b.wr(R["machi"], m >> 32)
    if a.ip4: b.wr(R["ip4"], int(ipaddress.IPv4Address(a.ip4)))
    if a.ip6:
        for k in range(4): b.wr(R["ip6"] + 16 * k, int(ipaddress.IPv6Address(a.ip6)) >> (96 - 32 * k))
    if a.prefix:
        n = ipaddress.ip_network(a.prefix, strict=False)
        for k in range(4): b.wr(R["pfx"] + 16 * k, int(n.network_address) >> (96 - 32 * k))
        b.wr(R["plen"], n.prefixlen)
    if a.size:
        w, h = (int(x) for x in a.size.lower().split("x"))
        if w * h > 2073600 or not 0 < w < 65536 or not 0 < h < 65536: sys.exit("the canvas holds at most 2073600 pixels (1920 x 1080)")
        b.wr(R["width"], w); b.wr(R["height"], h)
    if a.port: b.wr(R["port"], a.port)
    if a.protocols is not None:
        ctl &= ~0xF
        for p in (PROTO if a.protocols == "all" else [] if a.protocols == "none" else a.protocols.split(",")):
            if p not in PROTO: sys.exit(f"unknown protocol {p!r} (arp, ndp, v6, ping, tcp)")
            ctl |= PROTO[p]
    if first and (a.mac or a.protocols): ctl |= 0x70            # first configuration: canvas writer, prefix check, on-link mode
    if a.prefix_mode: ctl = ctl & ~0x40 | (0x40 if a.prefix_mode == "onlink" else 0)
    if a.prefix_check is not None: ctl = ctl & ~0x20 | a.prefix_check << 5
    if a.canvas is not None: ctl = ctl & ~0x10 | a.canvas << 4
    if a.clear:
        ctl ^= 0x100; b.wr(R["lctl"], b.rd(R["lctl"]) ^ 1 << 17)
    b.wr(R["pxctl"], ctl)
    if a.testgen is not None:
        rate, _, mode = a.testgen.partition(":")
        n = min(256, round(float(rate) * 1e6 * 256 / b.rd(R["freq"]))) if float(rate) else 0
        b.wr(R["tgen"], n | (0x10000 if mode == "rows" else 0))
    if a.measure:
        names = ("pixels", "bursts", "adrop", "bdrop", "pxv6", "tcppx", "rxf", "fbdbg")
        c0 = [b.rd(R[k]) for k in names]; t0 = time.time(); time.sleep(a.measure)
        c1 = [b.rd(R[k]) for k in names]; dt = time.time() - t0
        r = {k: ((y - x) & 0xFFFFFFFF) / dt / 1e6 for k, x, y in zip(names, c0, c1)}
        if b.rd(R["status"]) >> 31: print(f"scan-out: {r['fbdbg'] * 1e6:.1f} passes per second, {r['bursts'] * 256:.0f} MB/s over PCIe")
        print(f"over {dt:.1f} s, million per second: written {r['pixels']:.2f} pixels, dropped {r['adrop'] + r['bdrop']:.2f}; "
              f"received frames {r['rxf']:.2f}, pixelflut-v6 pixels {r['pxv6']:.2f}, TCP pixels {r['tcppx']:.2f}")
    if a.xreset:
        l = b.rd(R["lctl"]); b.wr(R["lctl"], l | 1 << 14); time.sleep(0.05); b.wr(R["lctl"], l & ~(1 << 14)); time.sleep(0.5)
    if a.clear_canvas or a.snapshot:
        if not os.path.exists(dev + "/framebuffer"): sys.exit("the canvas memory belongs to the pxfpga driver: load it first")
    if a.clear_canvas:
        b.wr(R["pxctl"], b.rd(R["pxctl"]) ^ 0x200)              # the canvas on the card
        with open(dev + "/framebuffer", "wb") as f: f.write(b"\0")
        time.sleep(0.1)
    if a.snapshot:
        w, h = b.rd(R["width"]), b.rd(R["height"])
        raw = open(dev + "/framebuffer", "rb").read(w * h * 4)
        rgb = bytearray(w * h * 3); rgb[0::3] = raw[2::4]; rgb[1::3] = raw[1::4]; rgb[2::3] = raw[0::4]    # memory is B, G, R, x
        with open(a.snapshot, "wb") as f: f.write(b"P6 %d %d 255\n" % (w, h) + rgb)
        print(f"wrote {a.snapshot} ({w}x{h})")
    status(b, dev)

if __name__ == "__main__":
    main()
