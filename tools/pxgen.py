#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""pxgen: Pixelflut traffic generator at 40G line rate (bitstream fpga/pxgen, PCI 1172:ca7a subsystem 0021) on a
second card, for load tests of the Pixelflut server.

  sudo tools/pxgen.py                                        # status: link, configuration, counters
  sudo tools/pxgen.py --dmac 02:ca:7a:00:00:01 --smac 02:ca:7a:00:00:02 --dip4 10.0.0.1 --sip4 10.0.0.200 --dport 1234
  sudo tools/pxgen.py --prefix 2001:db8:1:: --sip6 2001:db8::200 --region 0,0,1920,1080 --seed 0xa5c33c
  sudo tools/pxgen.py --mode tcp --conns 16 --syn            # one SYN per connection (generator stopped)
  sudo tools/pxgen.py --mode tcp --start --measure 5         # one pass, rates over 5 s; --cont: endless passes
  sudo tools/pxgen.py --mode v6 --order cols --cont --start  # pixelflut-v6, columns order, until --stop
  sudo tools/pxgen.py --gap 100                              # idle cycles after every frame (rate limit)
  sudo tools/pxgen.py --expect pass0.ppm --pass 0 --size 1920x1080   # what the server's canvas must show after pass 0

TCP text: 1494-byte segments of 72 lines "PX xxxx yyyy rrggbb\\n" on --conns connections (round robin), never looking at
the answers; checksums are 0 (the server checks the Ethernet FCS only). pixelflut-v6: one 54-byte frame per pixel to
<prefix>:xxxx:yyyy:rrgg:bb00. Colours: see fpga/pxgen/gen.v. Register map: fpga/pxgen/pxgen_sys.tcl.
"""
import argparse, glob, ipaddress, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pixelflut import Bar0, retimer

SYSID = 0xCA7A0021
R = dict(magic=0x10, uptime=0x20, sysid=0x40, status=0x50, temp=0x180, i2c1=0x200,
         gctl=0x500, dmaclo=0x510, dmachi=0x520, smaclo=0x530, smachi=0x540, sip4=0x550, dip4=0x560, ports=0x570, pfx=0x580,
         sip6=0x5A0, origin=0x5E0, size=0x5F0, originb=0x600, nconn=0x610, gap=0x620, seed=0x630, isn=0x640,
         gframes=0x700, gpixels=0x710, gpasses=0x720, gstall=0x730, gcycles=0x740, gstat=0x750,
         lctl=0x800, lstat=0x810, freq=0x820, align=0x920, rxf=0x940, rxcrc=0x950, txf=0x9C0)
RUN, TCP, COLS, CONT, SYN, CLR = 1, 2, 4, 8, 16, 256
TCLK = 10.3125e9 / 64                                           # generator clock (QSFP TX clock)
FRAME = {False: 64 + 20, True: 1494 + 4 + 20}                   # bytes on the wire per frame incl. FCS, preamble, gap

def find_device():
    for d in sorted(glob.glob("/sys/bus/pci/devices/*")):
        try:
            ids = [int(open(f"{d}/{f}").read(), 16) for f in ("vendor", "device", "subsystem_device")]
        except OSError:
            continue
        if ids == [0x1172, 0xCA7A, 0x0021]: return d
    sys.exit("no pxgen card (PCI 1172:ca7a, subsystem device 0021): is the bitstream loaded?")

def mac_int(s): return int(s.replace(":", ""), 16)
def mac_str(v): return ":".join(f"{(v >> (8 * k)) & 255:02x}" for k in range(5, -1, -1))
def bcd(v): return int(f"{v:04d}", 16)

def colour(x, y, e, seed):
    return (((x & 0xFF) ^ (seed >> 16) ^ e) & 0xFF, ((y & 0xFF) ^ (seed >> 8)) & 0xFF,
            ((((x >> 8) & 7) << 5 | ((y >> 8) & 7) << 2) ^ seed) & 0xFF)

def expect(path, b, e, size):
    """PPM of a canvas of `size` that is black except for the region painted in pass e."""
    W, H = size
    x0, y0 = b.rd(R["origin"]) & 0xFFFF, b.rd(R["origin"]) >> 16
    w, h = b.rd(R["size"]) & 0xFFFF, b.rd(R["size"]) >> 16
    seed = b.rd(R["seed"]) & 0xFFFFFF
    img = bytearray(W * H * 3)
    for y in range(y0, min(y0 + h, H)):
        for x in range(x0, min(x0 + w, W)):
            img[3 * (y * W + x):3 * (y * W + x) + 3] = bytes(colour(x, y, e & 0xFF, seed))
    with open(path, "wb") as f:
        f.write(f"P6\n{W} {H}\n255\n".encode() + img)
    print(f"{path}: pass {e}, region {x0},{y0} {w}x{h} in a {W}x{H} canvas")

def status(b, dev):
    rd = b.rd
    st, al, g = rd(R["lstat"]), rd(R["align"]), rd(R["gctl"])
    print(f"pxgen at {os.path.basename(dev)}: up {rd(R['uptime'])} s, FPGA {((rd(R['temp']) & 0x3FF) * 693 / 1024 - 265):.0f} C")
    print(f"  QSFP: {'module present' if not st >> 31 else 'NO MODULE'}  pll {st >> 28 & 1}  tx_ready {st >> 24 & 15:04b}  "
          f"lock-to-data {st >> 4 & 15:04b}  block lock {st >> 8 & 15:04b}  ALIGNED {st >> 30 & 1}  lane map "
          f"{[al >> (24 + 2 * k) & 3 for k in range(4)]}")
    print(f"  tx_mac frames {rd(R['txf'])}   rx_mac frames {rd(R['rxf'])} (crc errors {rd(R['rxcrc'])})")
    p = rd(R["ports"]); o, s = rd(R["origin"]), rd(R["size"])
    print(f"  {'TCP text' if g & TCP else 'pixelflut-v6'}, {'columns' if g & COLS else 'rows'}, {'continuous' if g & CONT else 'one pass'}, "
          f"{'RUNNING' if g & RUN else 'stopped'}   region {o & 0xFFFF},{o >> 16} {s & 0xFFFF}x{s >> 16}   seed 0x{rd(R['seed']) & 0xFFFFFF:06x}   gap {rd(R['gap'])}")
    print(f"  {mac_str(rd(R['smachi']) << 32 | rd(R['smaclo']))} -> {mac_str(rd(R['dmachi']) << 32 | rd(R['dmaclo']))}   "
          f"{ipaddress.IPv4Address(rd(R['sip4']))}:{p >> 16}.. -> {ipaddress.IPv4Address(rd(R['dip4']))}:{p & 0xFFFF}  ({rd(R['nconn'])} connections)")
    pfx = (rd(R["pfx"]) << 32 | rd(R["pfx"] + 0x10)) << 64
    s6 = 0
    for k in range(4): s6 = s6 << 32 | rd(R["sip6"] + 0x10 * k)
    print(f"  v6: {ipaddress.IPv6Address(s6)} -> {ipaddress.IPv6Address(pfx)}/64 + x:y:rgb")
    gs = rd(R["gstat"])
    print(f"  frames {rd(R['gframes'])}  pixels {rd(R['gpixels'])}  passes {rd(R['gpasses'])}  pass now {gs & 0xFF}  "
          f"{'busy' if gs >> 31 else 'idle'}   stall cycles {rd(R['gstall'])}  run cycles {rd(R['gcycles'])}")

def measure(b, secs):
    names = ("gframes", "gpixels", "gstall", "gcycles", "rxf")
    a = {n: b.rd(R[n]) for n in names}; t0 = time.time()
    time.sleep(secs)
    z = {n: b.rd(R[n]) for n in names}; dt = time.time() - t0
    d = {n: (z[n] - a[n]) & 0xFFFFFFFF for n in names}
    tcp = bool(b.rd(R["gctl"]) & TCP)
    fps, pps = d["gframes"] / dt, d["gpixels"] / dt
    print(f"{fps / 1e6:.3f} M frames/s   {pps / 1e6:.2f} M pixels/s   {fps * FRAME[tcp] * 8 / 1e9:.2f} Gb/s on the wire   "
          f"tx_mac backpressure {100 * d['gstall'] / max(1, dt * TCLK):.1f} % of cycles   frames back from the server {d['rxf'] / dt:.0f}/s")

def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dmac"); ap.add_argument("--smac"); ap.add_argument("--dip4"); ap.add_argument("--sip4")
    ap.add_argument("--dport", type=int); ap.add_argument("--sport", type=int, help="source port of connection 0")
    ap.add_argument("--prefix", help="pixelflut-v6 prefix (upper 64 bits used)"); ap.add_argument("--sip6")
    ap.add_argument("--region", help="x,y,w,h (TCP: w multiple of 8 in rows order, h in columns order)")
    ap.add_argument("--conns", type=int); ap.add_argument("--gap", type=int); ap.add_argument("--seed", type=lambda s: int(s, 0))
    ap.add_argument("--isn", type=lambda s: int(s, 0))
    ap.add_argument("--mode", choices=("v6", "tcp")); ap.add_argument("--order", choices=("rows", "cols"))
    ap.add_argument("--cont", type=int, choices=(0, 1))
    ap.add_argument("--syn", action="store_true", help="one SYN per connection (stops the generator first)")
    ap.add_argument("--start", action="store_true"); ap.add_argument("--stop", action="store_true")
    ap.add_argument("--clear", action="store_true", help="clear the generator counters")
    ap.add_argument("--measure", type=float, metavar="SECONDS")
    ap.add_argument("--retimer-rate", choices=("10.3125", "10.9375", "12.5"))
    ap.add_argument("--expect", metavar="FILE.ppm"); ap.add_argument("--pass", dest="epoch", type=int, default=0)
    ap.add_argument("--size", default="1920x1080", help="canvas size for --expect")
    a = ap.parse_args()
    dev = find_device()
    b = Bar0(dev)
    if b.rd(R["magic"]) != 0xCA7A0001 or b.rd(R["sysid"]) != SYSID:
        sys.exit(f"{dev}: not the pxgen bitstream (sysid 0x{b.rd(R['sysid']):08x})")
    if a.retimer_rate: retimer(b, a.retimer_rate)
    g = b.rd(R["gctl"])
    if a.stop or a.syn or a.start: g &= ~RUN; b.wr(R["gctl"], g); time.sleep(0.01)
    if a.dmac: v = mac_int(a.dmac); b.wr(R["dmaclo"], v); b.wr(R["dmachi"], v >> 32)
    if a.smac: v = mac_int(a.smac); b.wr(R["smaclo"], v); b.wr(R["smachi"], v >> 32)
    if a.dip4: b.wr(R["dip4"], int(ipaddress.IPv4Address(a.dip4)))
    if a.sip4: b.wr(R["sip4"], int(ipaddress.IPv4Address(a.sip4)))
    p = b.rd(R["ports"])
    if a.dport is not None: p = (p & 0xFFFF0000) | a.dport
    if a.sport is not None: p = (p & 0xFFFF) | a.sport << 16
    b.wr(R["ports"], p)
    if a.prefix:
        v = int(ipaddress.IPv6Address(a.prefix.split("/")[0])) >> 64
        b.wr(R["pfx"], v >> 32); b.wr(R["pfx"] + 0x10, v)
    if a.sip6:
        v = int(ipaddress.IPv6Address(a.sip6))
        for k in range(4): b.wr(R["sip6"] + 0x10 * k, v >> (96 - 32 * k))
    if a.region:
        x, y, w, h = (int(v) for v in a.region.split(","))
        b.wr(R["origin"], y << 16 | x); b.wr(R["size"], h << 16 | w); b.wr(R["originb"], bcd(y) << 16 | bcd(x))
    if a.conns: b.wr(R["nconn"], a.conns)
    if a.gap is not None: b.wr(R["gap"], a.gap)
    if a.seed is not None: b.wr(R["seed"], a.seed)
    if a.isn is not None: b.wr(R["isn"], a.isn)
    if a.mode: g = (g | TCP) if a.mode == "tcp" else (g & ~TCP)
    if a.order: g = (g | COLS) if a.order == "cols" else (g & ~COLS)
    if a.cont is not None: g = (g | CONT) if a.cont else (g & ~CONT)
    b.wr(R["gctl"], g)
    if a.clear: g ^= CLR; b.wr(R["gctl"], g)
    if a.syn:
        g ^= SYN; b.wr(R["gctl"], g); time.sleep(0.05)
        print(f"SYN sent on {b.rd(R['nconn'])} connections")
    if a.start:
        if g & TCP:
            o, s = b.rd(R["origin"]), b.rd(R["size"])
            w, h = s & 0xFFFF, s >> 16
            if (w if not g & COLS else h) % 8 or (not g & CONT and (w * h) % 72):
                print("warning: TCP needs w (rows) or h (columns) divisible by 8, and w*h divisible by 72 for a single pass to end")
        g |= RUN; b.wr(R["gctl"], g)
    if a.measure: measure(b, a.measure)
    if a.expect:
        W, H = (int(v) for v in a.size.split("x"))
        expect(a.expect, b, a.epoch, (W, H))
    if not (a.measure or a.expect): status(b, dev)

if __name__ == "__main__":
    main()
