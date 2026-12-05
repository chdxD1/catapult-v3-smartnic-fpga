#!/usr/bin/env python3
"""Dump the card's configuration flash (N25Q00AA, 128 MiB) through the `flashdump` bitstream.

  sudo tools/flash_dump.py out.bin [--size BYTES] [--sce 6] [--no-en4b]
Reads 16 KiB blocks into the FPGA buffer and copies them over PCIe; prints progress.
"""
import argparse, ctypes, glob, mmap, os, struct, sys, time, hashlib

VENDOR, DEVICE = 0x1172, 0xCA7A
R = {"magic": 0x10, "faddr": 0x60, "fctl": 0x70, "fstat": 0x80, "buf": 0x4000}
BLOCK = 16384

def find_device():
    for d in sorted(glob.glob("/sys/bus/pci/devices/*")):
        try:
            if (int(open(d + "/vendor").read(), 16), int(open(d + "/device").read(), 16)) == (VENDOR, DEVICE): return d
        except OSError: pass
    sys.exit("flashdump device not found")

class Bar0:
    def __init__(self, d):
        start, end = (int(x, 16) for x in open(d + "/resource").readline().split()[:2])
        self.size = end - start + 1
        try:
            with open(d + "/enable", "w") as f: f.write("1")
        except OSError: pass
        self.fd = os.open(d + "/resource0", os.O_RDWR | os.O_SYNC)
        self.m = mmap.mmap(self.fd, self.size, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
        self.words = (ctypes.c_uint32 * (self.size // 4)).from_buffer(self.m)
    def rd(self, off): return self.words[off >> 2]
    def wr(self, off, val): self.words[off >> 2] = val & 0xFFFFFFFF
    def block(self, off, n):
        w = self.words; base = off >> 2
        return struct.pack("<%dI" % (n // 4), *[w[base + i] for i in range(n // 4)])

def read_block(b, addr, n, sce, en4b, toggle):
    b.wr(R["faddr"], addr)
    ctl = (n - 1) | (toggle << 16) | (en4b << 17) | (sce << 19)
    b.wr(R["fctl"], ctl)
    t0 = time.time()
    while True:
        st = b.rd(R["fstat"])                                   # [31:16] bytes, [7:4] state, [3] asmi busy, [2] done, [1] fsm busy
        if st & 4 and not st & 2: break                         # done, fsm idle
        if time.time() - t0 > 2: raise RuntimeError(f"timeout, fstat=0x{st:08x}")
    got = st >> 16
    if got != n: raise RuntimeError(f"fsm delivered {got} bytes, wanted {n} (fstat=0x{st:08x})")
    return b.block(R["buf"], n)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out"); ap.add_argument("--size", type=lambda s: int(s, 0), default=128 * 1024 * 1024)
    ap.add_argument("--sce", type=int, default=6); ap.add_argument("--no-en4b", action="store_true")
    ap.add_argument("--probe", action="store_true", help="read the first block only and show it")
    a = ap.parse_args()
    b = Bar0(find_device())
    if b.rd(R["magic"]) != 0xCA7A0001: sys.exit("magic mismatch")
    toggle = (b.rd(R["fctl"]) >> 16) & 1
    if a.probe:
        toggle ^= 1; data = read_block(b, 0, 256, a.sce, 0 if a.no_en4b else 1, toggle)
        for i in range(0, 64, 16): print("%06x: %s" % (i, data[i:i+16].hex(" ")))
        print("distinct bytes in 256:", len(set(data)))
        return
    h = hashlib.sha256(); t0 = time.time()
    with open(a.out, "wb") as f:
        for off in range(0, a.size, BLOCK):
            toggle ^= 1
            data = read_block(b, off, BLOCK, a.sce, (1 if (off == 0 and not a.no_en4b) else 0), toggle)
            f.write(data); h.update(data)
            if off % (4 * 1024 * 1024) == 0:
                print(f"{off >> 20:4d} MiB  {time.time() - t0:6.1f} s", flush=True)
    print(f"done: {a.size} bytes in {time.time() - t0:.1f} s, sha256 {h.hexdigest()}")

if __name__ == "__main__":
    main()
