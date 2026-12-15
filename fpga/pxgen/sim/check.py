#!/usr/bin/env python3
"""Check frames.txt from tb_gen against the generator's definition (pxgen/gen.v header)."""
import sys
mode, order, x0, y0, w, h, nc = sys.argv[1], int(sys.argv[2]), *map(int, sys.argv[3:8])
seed = 0xA5C33C
def colour(x, y, e):
    return ((x & 0xFF) ^ (seed >> 16) ^ e) & 0xFF, ((y & 0xFF) ^ (seed >> 8)) & 0xFF, ((((x >> 8) & 7) << 5 | ((y >> 8) & 7) << 2) ^ seed) & 0xFF
def scan():
    e = 0
    while True:
        if order == 0:
            for y in range(y0, y0 + h):
                for x in range(x0, x0 + w): yield x, y, e
        else:
            for x in range(x0, x0 + w):
                for y in range(y0, y0 + h): yield x, y, e
        e += 1
frames = [bytes.fromhex(l.strip()) for l in open("frames.txt") if l.strip()]
px = scan(); errs = 0
def err(m):
    global errs; errs += 1
    if errs < 10: print("ERROR", m)
if mode == "v6":
    for n, f in enumerate(frames):
        if len(f) != 54 or f[12:14] != b"\x86\xdd" or f[14] != 0x60 or f[20] != 0x3B: err(f"frame {n}: header {f[:24].hex()}"); continue
        d = f[38:54]
        if d[:8] != bytes.fromhex("20010db800000001"): err(f"frame {n}: prefix {d[:8].hex()}")
        x, y, e = next(px); r, g, b = colour(x, y, e)
        if (int.from_bytes(d[8:10], "big"), int.from_bytes(d[10:12], "big"), d[12], d[13], d[14], d[15]) != (x, y, r, g, b, 0):
            err(f"frame {n}: got {d[8:].hex()} want x={x} y={y} rgb={r:02x}{g:02x}{b:02x}")
    print(f"v6: {len(frames)} frames, {errs} errors")
else:
    seqs = {}; nsyn = 0; lines = 0
    for n, f in enumerate(frames):
        if f[12:14] != b"\x08\x00" or f[14] != 0x45 or f[23] != 6: err(f"frame {n}: not IPv4/TCP"); continue
        sport, dport = int.from_bytes(f[34:36], "big"), int.from_bytes(f[36:38], "big")
        seq, flags, iplen = int.from_bytes(f[38:42], "big"), f[47], int.from_bytes(f[16:18], "big")
        c = sport - 50000
        if flags == 0x02:
            if len(f) != 54 or iplen != 40: err(f"SYN {n}: len {len(f)} iplen {iplen}")
            if seq != 0x10000000 + (c << 24): err(f"SYN {n}: seq {seq:x}")
            seqs[c] = seq + 1; nsyn += 1; continue
        if flags != 0x18 or len(f) != 1494 or iplen != 1480: err(f"frame {n}: flags {flags:x} len {len(f)} iplen {iplen}"); continue
        if seqs.get(c) != seq: err(f"frame {n}: conn {c} seq {seq:x} want {seqs.get(c, 0):x}")
        seqs[c] = seq + 1440
        pl = f[54:]
        for k in range(72):
            x, y, e = next(px); r, g, b = colour(x, y, e)
            want = f"PX {x:04d} {y:04d} {r:02x}{g:02x}{b:02x}\n".encode()
            got = pl[20*k:20*k+20]
            if got != want: err(f"frame {n} line {k}: {got!r} want {want!r}")
            lines += 1
    print(f"tcp: {nsyn} SYNs, {len(frames) - nsyn} segments, {lines} lines, connections {sorted(seqs)}, {errs} errors")
sys.exit(1 if errs else 0)
