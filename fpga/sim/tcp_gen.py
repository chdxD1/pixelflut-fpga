#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Generate the stimulus for tb_tcp.v (frames as hex lines "<err> <hex bytes>") and check its output.
   tcp_gen.py gen <frames.txt>          tcp_gen.py check <out.txt>            (tb_tcp: the engine alone)
   tcp_gen.py chaingen <frames.txt>     tcp_gen.py chaincheck <out.txt>       (tb_chain: MAC loop, all protocols)
   tcp_gen.py stressgen <frames.txt>    tcp_gen.py stresscheck <out.txt>      (tb_tcp: random lines, random segments)"""
import struct, sys, ipaddress

MYMAC = bytes.fromhex("02ca7a000002"); CLI = bytes.fromhex("aabbccddee01")
MY4 = ipaddress.ip_address("10.0.0.1").packed; C4 = ipaddress.ip_address("10.0.0.9").packed
MY6 = ipaddress.ip_address("2001:db8::1").packed; C6 = ipaddress.ip_address("2001:db8:1::9").packed
PORT = 1234

def csum(b):
    if len(b) & 1: b += b"\0"
    s = sum(struct.unpack("!%dH" % (len(b) // 2), b))
    while s >> 16: s = (s & 0xFFFF) + (s >> 16)
    return s

def seg(v6, sport, seq, ack, flags, data=b"", opts=b""):
    src, dst = (C6, MY6) if v6 else (C4, MY4)
    doff = 5 + len(opts) // 4
    tcp = struct.pack("!HHIIBBHHH", sport, PORT, seq, ack, doff << 4, flags, 65535, 0, 0) + opts + data
    ph = src + dst + (struct.pack("!IHBB", len(tcp), 0, 0, 6) if v6 else struct.pack("!BBH", 0, 6, len(tcp)))
    tcp = tcp[:16] + struct.pack("!H", 0xFFFF ^ csum(ph + tcp)) + tcp[18:]
    if v6:
        ip = struct.pack("!IHBB", 0x60000000, len(tcp), 6, 64) + src + dst
        et = b"\x86\xdd"
    else:
        ip = struct.pack("!BBHHHBBH", 0x45, 0, 20 + len(tcp), 0, 0x4000, 64, 6, 0) + src + dst
        ip = ip[:10] + struct.pack("!H", 0xFFFF ^ csum(ip)) + ip[12:]
        et = b"\x08\x00"
    f = MYMAC + CLI + et + ip + tcp
    return f + bytes(max(0, 60 - len(f)))

FIN, SYN, RST, PSH, ACK = 1, 2, 4, 8, 16
LONG = b"".join(b"PX %d %d 0a0b0c\n" % (n, n) for n in range(100, 190))

def scenario(conns=((0, 40000), (1, 40001), (0, 40002)), rb=lambda x, y: (x & 255) << 16 | (y & 255) << 8 | 0x5A):
    """rb(x, y) = the colour a read-back returns (tb_tcp models the canvas as {x, y, 0x5A})"""
    """yields (err, frame, expectation) with expectation = None or (flags, ack, payload)"""
    out, pix = [], []
    help_ = b"PX x y rrggbb[aa]: set a pixel\nPX x y: get a pixel\nSIZE: canvas size\n"
    for v6, sp in conns:
        s = 1000
        out.append((0, seg(v6, sp, s, 0, SYN, opts=bytes.fromhex("020405b401010402")), (SYN | ACK, s + 1, b"")))
        s += 1
        out.append((0, seg(v6, sp, s, 1, ACK), None))
        def data(d, reply, err=0, off=0, expect=True):
            nonlocal s
            exp = (ACK | (PSH if reply else 0), s + (0 if off or err else len(d)), reply) if expect else None
            out.append((err, seg(v6, sp, s + off, 1, ACK | PSH, d), exp))
            if not off and not err: s += len(d)
        data(b"SIZE\n", b"SIZE 1920 1080\n")
        data(b"PX 10 20 ff88", b"")
        data(b"00\nPX 1 2\nPX 5 6 80\nPX 7 8 11223300\nPX 9 9 112233ff\r\nGARBAGE\nHELP\n", b"PX 1 2 %06x\n" % rb(1, 2) + help_)
        pix += [(10, 20, 0xff8800), (5, 6, 0x808080), (9, 9, 0x112233)]
        data(b"PX 0 0 ffffff\n", b"", off=100)                      # out of order: duplicate ACK, not parsed
        data(b"PX 3 3 010101\n", b"", err=1, expect=False)          # bad FCS: painted but not acknowledged
        pix += [(3, 3, 0x010101)]
        data(b"PX 3 3 020202\n", b"")
        pix += [(3, 3, 0x020202)]
        data(LONG, b"")
        pix += [(n, n, 0x0a0b0c) for n in range(100, 190)]
        data(b"PX 65535 0\nPX 1919 1079\n", b"PX 1919 1079 %06x\n" % rb(1919, 1079))    # outside the canvas: no answer
        out.append((0, seg(v6, sp, s, 1, ACK | FIN), (ACK | FIN, s + 1, b"")))
        s += 1
        out.append((0, seg(v6, sp, s, 2, ACK), None))
        out.append((0, seg(v6, sp, s, 2, ACK | PSH, b"SIZE\n"), (RST | ACK, s + 5, b"")))
    return out, pix

def canvas(pixels):
    c = {}
    for x, y, v in pixels: c[(x, y)] = v
    return c

def check(path, conns=None, extra=None):
    frames, pix = scenario(*([conns, lambda x, y: 0] if conns else []))
    exp = [(f, e) for err, f, e in frames if e is not None]
    got_f, got_p = [], []
    for line in open(path):
        t = line.split()
        if t[0] == "F" and (extra is None or bytes.fromhex(t[1])[23 if t[1][24:28] == "0800" else 20] == 6): got_f.append(bytes.fromhex(t[1]))
        elif t[0] == "P": got_p.append((int(t[1]), int(t[2]), int(t[3], 16)))
    fails = 0
    def bad(msg):
        nonlocal fails; fails += 1; print("FAIL:", msg)
    # a frame that falls back to the sequential engine paints its pixels again: the canvas (last write per
    # position) and the set of pixels must be the expected ones
    if extra is None and (set(got_p) != set(pix) or canvas(got_p) != canvas(pix)):
        bad("pixels differ: got %d, expected %d; e.g. %s" % (len(got_p), len(pix), sorted(set(got_p) ^ set(pix))[:6]))
    if len(got_f) != len(exp): bad("%d reply frames, expected %d" % (len(got_f), len(exp)))
    snd = {}
    for n, (g, (req, (flags, ack, payload))) in enumerate(zip(got_f, exp)):
        v6 = req[12:14] == b"\x86\xdd"
        if g[:6] != CLI or g[6:12] != MYMAC or g[12:14] != req[12:14]: bad("frame %d ethernet" % n)
        if v6:
            ip, tcp = g[14:54], g[54:]
            plen = struct.unpack("!H", ip[4:6])[0]
            if ip[:4] != b"\x60\0\0\0" or ip[6] != 6 or ip[8:24] != MY6 or ip[24:40] != C6: bad("frame %d ipv6 header" % n)
            ph = ip[8:40] + struct.pack("!IHBB", plen, 0, 0, 6)
        else:
            ip, tcp = g[14:34], g[34:]
            plen = struct.unpack("!H", ip[2:4])[0] - 20
            if ip[0] != 0x45 or ip[9] != 6 or ip[12:16] != MY4 or ip[16:20] != C4 or csum(ip) != 0xFFFF: bad("frame %d ipv4 header" % n)
            ph = ip[12:20] + struct.pack("!BBH", 0, 6, plen)
        tcp = tcp[:plen]
        if len(tcp) != plen: bad("frame %d truncated" % n); continue
        if csum(ph + tcp) != 0xFFFF: bad("frame %d tcp checksum" % n)
        sport, dport, seq, gack, doff, gflags, win = struct.unpack("!HHIIBBH", tcp[:16])
        rsport = struct.unpack("!H", req[(54 if v6 else 34):][:2])[0]
        if sport != PORT or dport != rsport: bad("frame %d ports" % n)
        data = tcp[(doff >> 4) * 4:]
        if gflags != flags: bad("frame %d flags %02x, expected %02x" % (n, gflags, flags))
        if gack != ack and not flags & RST: bad("frame %d ack %d, expected %d" % (n, gack, ack))
        if data != payload: bad("frame %d payload %r, expected %r" % (n, data, payload))
        if flags & SYN:
            snd[dport] = seq + 1
            if tcp[20:24] != struct.pack("!BBH", 2, 4, 1440 if v6 else 1460): bad("frame %d mss option" % n)
        elif not flags & RST:
            if seq != snd[dport]: bad("frame %d seq %d, expected %d" % (n, seq, snd[dport]))
            snd[dport] += len(data)
    if extra is not None: fails += extra(path, pix)
    print("%s: %d failures, %d TCP reply frames, %d TCP pixels" % ("tb_tcp" if extra is None else "tb_chain", fails, len(got_f), len(pix)))
    return fails

# ---- tb_chain: connectionless protocols in front of one TCP connection of each IP version ----
PFX = ipaddress.ip_address("2001:db8::").packed[:8]
def v6pix(x, y, rgb, proto=17):
    dst = PFX + struct.pack("!HHI", x, y, rgb << 8)
    f = MYMAC + CLI + b"\x86\xdd" + struct.pack("!IHBB", 0x60000000, 8, proto, 64) + C6 + dst + bytes(8)
    return f
def chain_frames():
    fr, pix = [], []
    arp = bytes.fromhex("ffffffffffff") + CLI + b"\x08\x06" + struct.pack("!HHBBH", 1, 0x800, 6, 4, 1) + CLI + C4 + bytes(6) + MY4
    fr.append((0, arp + bytes(60 - len(arp))))
    tgt = PFX + struct.pack("!HHI", 0x141, 0x87, 0x11223300)
    ns = bytes.fromhex("3333ff223300") + CLI + b"\x86\xdd" + struct.pack("!IHBB", 0x60000000, 32, 58, 255) + C6 + bytes.fromhex("ff0200000000000000000001ff223300") \
         + struct.pack("!BBHI", 135, 0, 0, 0) + tgt + b"\x01\x01" + CLI
    fr.append((0, ns))
    for n in range(300):                                   # three rows in order: write combining
        x, y, c = 500 + n % 100, 20 + n // 100, 0x400000 + n
        fr.append((0, v6pix(x, y, c))); pix.append((x, y, c))
    for n in range(100):                                   # scattered
        x, y, c = (n * 37) % 1920, (n * 91) % 1080, 0x800000 + n
        fr.append((0, v6pix(x, y, c, 58))); pix.append((x, y, c))
    fr.append((0, v6pix(1920, 0, 0xffffff)))               # outside the canvas
    fr.append((1, v6pix(1, 1, 0xffffff)))                  # bad FCS: ignored
    ping = MYMAC + CLI + b"\x86\xdd" + struct.pack("!IHBB", 0x60000000, 16, 58, 64) + C6 + MY6 + struct.pack("!BBHHH", 128, 0, 0, 7, 9) + b"\xcc" + struct.pack("!HH", 77, 88) + b"\xa0\xb0\xc0"
    fr.append((0, ping)); pix.append((77, 88, 0xa0b0c0))
    psz = MYMAC + CLI + b"\x86\xdd" + struct.pack("!IHBB", 0x60000000, 9, 58, 64) + C6 + MY6 + struct.pack("!BBHHH", 128, 0, 0, 7, 10) + b"\xaa"
    fr.append((0, psz))
    tcp, tpix = scenario(CH_CONNS, lambda x, y: 0)
    return fr + [(e, f) for e, f, x in tcp], pix + tpix
CH_CONNS = ((0, 40000), (1, 40001))
def chain_extra(path, tpix):
    fails = 0
    frames, pix = chain_frames()
    exp = {}
    for x, y, c in pix: exp[x + y * 1920] = c
    exp.pop(3 + 3 * 1920 + 0, None); exp[3 + 3 * 1920] = 0x020202   # the bad-FCS TCP pixel may be painted first; the good one wins
    got, others = {}, []
    for line in open(path):
        t = line.split()
        if t[0] == "M": got[int(t[1])] = int(t[2], 16)
        elif t[0] == "F":
            b = bytes.fromhex(t[1])
            if b[12:14] == b"\x08\x06" or (b[12:14] == b"\x86\xdd" and b[20] == 58): others.append(b)
    if got != exp:
        fails += 1
        d = [(k, got.get(k), exp.get(k)) for k in sorted(set(got) | set(exp)) if got.get(k) != exp.get(k)]
        print("FAIL: framebuffer differs in %d words, first %s" % (len(d), d[:5]))
    kinds = sorted((b[12:14].hex(), b[54] if b[12] == 0x86 else b[21]) for b in others)
    if kinds != [("0806", 2), ("86dd", 129), ("86dd", 136)]:
        fails += 1; print("FAIL: replies seen:", kinds)
    for b in others:
        if b[:6] != CLI or b[6:12] != MYMAC: fails += 1; print("FAIL: reply ethernet header")
        if b[12] == 0x86:
            plen = struct.unpack("!H", b[18:20])[0]
            if csum(b[22:54] + struct.pack("!IHBB", plen, 0, 0, 58) + b[54:54 + plen]) != 0xFFFF: fails += 1; print("FAIL: icmpv6 checksum")
    print("tb_chain: %d framebuffer words, replies %s" % (len(got), kinds))
    return fails

# ---- stress: one long random command stream per connection, cut into random segments ----
def stress(seed=1, nlines=4000):
    """returns (frames, pixels, final ack per source port): pixels as the byte-per-clock parser of tcpeng paints them"""
    import random, re
    rnd = random.Random(seed)
    frames, pix, final = [], [], {}
    for v6, sp in ((0, 41000), (1, 41001)):
        lines = []
        for n in range(nlines):
            k = rnd.random()
            x, y = rnd.choice((0, 7, 42, 640, 1919, 9999, rnd.randrange(2000))), rnd.choice((0, 3, 99, 1079, rnd.randrange(1200)))
            c = b"%06x" % rnd.getrandbits(24)
            if k < 0.70: l = b"PX %d %d %s" % (x, y, c)
            elif k < 0.76: l = b"PX %d %d %02x" % (x, y, rnd.getrandbits(8))
            elif k < 0.82: l = b"PX %d %d %s%02x" % (x, y, c, rnd.choice((0, 0, 255, 17)))
            elif k < 0.86: l = b"PX %d %d %s\r" % (x, y, c.upper())
            elif k < 0.88: l = b"PX %05d %04d %s" % (x, y, c)
            elif k < 0.90: l = bytes(rnd.choice(b"PX 0123456789abcdefg\r") for _ in range(rnd.randrange(0, 31)))
            elif k < 0.92: l = b"x" * rnd.randrange(32, 80)                       # overlong: discarded
            elif k < 0.94: l = rnd.choice((b"", b"PX", b"PX 1", b"PX 1 2 3", b"PX 1 2 12345", b"PX  1 2 ffffff", b"PX 1 2 ffffff ", b"PX 1 2 gggggg", b"PY 1 2 ffffff"))
            else: l = b"PX %d %d %s" % (x, y, c)
            lines.append(l)
        stream = b"\n".join(lines) + b"\n"
        for l in lines:
            m = re.fullmatch(rb"PX (\d+) (\d+) ([0-9a-fA-F]+)", l.replace(b"\r", b""))
            if not m or len(m.group(3)) not in (2, 6, 8) or len(l) > 31: continue
            v = int(m.group(3), 16)
            if len(m.group(3)) == 8:
                if v & 255 == 0: continue
                v >>= 8
            elif len(m.group(3)) == 2: v = v * 0x010101
            pix.append((int(m.group(1)) & 0xFFFF, int(m.group(2)) & 0xFFFF, v))
        seq = 5000
        frames.append((0, seg(v6, sp, seq, 0, SYN, opts=bytes.fromhex("020405b401010402")))); seq += 1
        pos = 0
        while pos < len(stream):
            n = rnd.choice((1, 2, 5, 31, 32, 33, 64, 100, 536, 1448, 1460, rnd.randrange(1, 1461)))
            opts = rnd.choice((b"", b"", bytes.fromhex("0101080a0000000100000002"), bytes.fromhex("01010101")))
            d = stream[pos:pos + n]
            frames.append((0, seg(v6, sp, seq, 1, ACK | PSH, d, opts))); seq += len(d); pos += len(d)
        final[sp] = seq
    # 300 connections at once, their segments interleaved and cut inside lines: the unfinished line of every
    # connection has to come back from the connection table
    conns = []
    for n in range(300):
        v6, sp = n & 1, 42000 + 7 * n
        lines = [b"PX %d %d %06x" % (n, k, rnd.getrandbits(24)) for k in range(8)]
        pix += [(n, k, int(l[-6:], 16)) for k, l in enumerate(lines)]
        stream = b"\n".join(lines) + b"\n"
        cuts = sorted(rnd.sample(range(1, len(stream)), 5))
        conns.append([v6, sp, 7000, [stream[i:j] for i, j in zip([0] + cuts, cuts + [len(stream)])]])
        frames.append((0, seg(v6, sp, 7000, 0, SYN, opts=bytes.fromhex("020405b401010402")))); conns[-1][2] += 1
    for r in range(6):
        for c in rnd.sample(conns, len(conns)):
            d = c[3][r]
            frames.append((0, seg(c[0], c[1], c[2], 1, ACK | PSH, d))); c[2] += len(d)
    for c in conns: final[c[1]] = c[2]
    return frames, pix, final

def stress_check(path):
    frames, pix, final = stress()
    got_p, acks, nf = [], {}, 0
    for line in open(path):
        t = line.split()
        if t[0] == "P": got_p.append((int(t[1]), int(t[2]), int(t[3], 16)))
        elif t[0] == "F":
            g = bytes.fromhex(t[1]); nf += 1
            tcp = g[54:] if g[12:14] == b"\x86\xdd" else g[34:]
            acks[struct.unpack("!H", tcp[2:4])[0]] = struct.unpack("!I", tcp[8:12])[0]
    fails = 0
    if set(got_p) != set(pix) or canvas(got_p) != canvas(pix):      # repainted pixels are fine, see check()
        fails += 1
        d = sorted(set(got_p) ^ set(pix))
        print("FAIL: pixels differ: got %d, expected %d; e.g. %s" % (len(got_p), len(pix), d[:6]))
    if acks != final: fails += 1; print("FAIL: final acks %s, expected %s" % (acks, final))
    if nf != len(frames): fails += 1; print("FAIL: %d reply frames for %d segments" % (nf, len(frames)))
    print("tb_tcp stress: %d failures, %d segments, %d pixels" % (fails, len(frames), len(pix)))
    return fails

def perf():
    """one connection, 300 full segments of nothing but pixel writes: the streaming path at its best"""
    import random
    rnd = random.Random(7)
    lines = [b"PX %d %d %06x" % (rnd.randrange(1920), rnd.randrange(1080), rnd.getrandbits(24)) for _ in range(24000)]
    stream = b"\n".join(lines) + b"\n"
    pix = [tuple(int(v, 16 if i == 2 else 10) for i, v in enumerate(l.split()[1:])) for l in lines]
    frames, seq = [(0, seg(0, 43000, 9000, 0, SYN, opts=bytes.fromhex("020405b401010402")))], 9001
    for pos in range(0, len(stream), 1448):
        d = stream[pos:pos + 1448]
        frames.append((0, seg(0, 43000, seq, 1, ACK, d, bytes.fromhex("0101080a0000000100000002")))); seq += len(d)
    return frames, pix, {43000: seq}, len(stream)

if sys.argv[1] == "perfgen":
    with open(sys.argv[2], "w") as f:
        for err, fr in perf()[0]: f.write("%d %d %s\n" % (err, len(fr), " ".join("%02x" % b for b in fr)))
elif sys.argv[1] == "perfcheck":
    frames, pix, final, nbytes = perf()
    got = [(int(t[1]), int(t[2]), int(t[3], 16)) for t in (l.split() for l in open(sys.argv[2])) if t[0] == "P"]
    words = sum((len(f) + 31) // 32 for e, f in frames)
    print("tb_tcp perf: %s, %d pixels in %d payload bytes, %d frame words" % ("pixels in order" if got == pix else "PIXELS DIFFER (%d of %d)" % (len(got), len(pix)), len(pix), nbytes, words))
    sys.exit(0 if got == pix else 1)
elif sys.argv[1] == "stressgen":
    with open(sys.argv[2], "w") as f:
        for err, fr in stress()[0]: f.write("%d %d %s\n" % (err, len(fr), " ".join("%02x" % b for b in fr)))
elif sys.argv[1] == "stresscheck":
    sys.exit(1 if stress_check(sys.argv[2]) else 0)
elif sys.argv[1] == "gen":
    with open(sys.argv[2], "w") as f:
        for err, fr, e in scenario()[0]: f.write("%d %d %s\n" % (err, len(fr), " ".join("%02x" % b for b in fr)))
elif sys.argv[1] == "chaingen":
    with open(sys.argv[2], "w") as f:
        for err, fr in chain_frames()[0]: f.write("%d %d %s\n" % (err, len(fr), " ".join("%02x" % b for b in fr)))
elif sys.argv[1] == "chaincheck":
    sys.exit(1 if check(sys.argv[2], CH_CONNS, chain_extra) else 0)
else:
    sys.exit(1 if check(sys.argv[2]) else 0)
