#!/usr/bin/env python3
"""Host side of the `niclisten` bitstream: what does the ConnectX-4 Lx send on its 4 lanes towards the FPGA?

  sudo tools/nic_listen.py                 # lock status + recovered clock per lane
  sudo tools/nic_listen.py --watch         # same, once per second
  sudo tools/nic_listen.py --capture [--out prefix]   # capture 1024 blocks per lane, analyse (64b/66b framing, block types)
  sudo tools/nic_listen.py --xreset        # pulse the transceiver reset controller
  --ltr MASK / --ltd MASK  force CDR lock-to-reference / lock-to-data per lane (0 = automatic), --capall capture every cycle
Register map: niclisten_sys.tcl. Line rate = rx_clkout x 64 (Enhanced PCS, 64-bit PMA width).
"""
import argparse, ctypes, glob, mmap, os, sys, time, collections

VENDOR, DEVICE = 0x1172, 0xCA7A
R = {"magic": 0x10, "sysid": 0x40, "lctl": 0x60, "lstat": 0x70, "freq": 0x80, "cap": 0x10000, "capstride": 0x4000}
NBLK = 1024
BLOCK_TYPES = {0x1E: "C (idle/err)", 0x2D: "O4+S4", 0x33: "S4", 0x4B: "O0 ordered set", 0x55: "O0+O4", 0x66: "O0+S4", 0x78: "S0 start",
               0x87: "T0", 0x99: "T1", 0xAA: "T2", 0xB4: "T3", 0xCC: "T4", 0xD2: "T5", 0xE1: "T6", 0xFF: "T7"}

def find_device():
    for d in sorted(glob.glob("/sys/bus/pci/devices/*")):
        try:
            if (int(open(d + "/vendor").read(), 16), int(open(d + "/device").read(), 16)) == (VENDOR, DEVICE): return d
        except OSError: pass
    sys.exit("niclisten device (1172:ca7a) not found")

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

def bits4(v, name): return f"{name}={v & 0xF:04b}"
def status(b):
    st = b.rd(R["lstat"])
    f = [b.rd(R["freq"] + 16 * i) for i in range(4)]
    print("lane:            3210")
    for name, sh in (("lockedtoref", 0), ("lockedtodata", 4), ("blk_lock", 8), ("rx_ready", 12), ("cal_busy", 16), ("cap_done", 20), ("data_valid", 24)):
        print(f"  {name:13s}  {(st >> sh) & 0xF:04b}")
    for i in range(4):
        rate = f[i] * 64 / 1e9
        print(f"  lane {i}: rx_clkout {f[i] / 1e6:9.3f} MHz -> line rate {rate:7.4f} Gb/s" + ("   (CDR idle)" if f[i] == 0 else ""))
    print(f"  lctl 0x{b.rd(R['lctl']):08x}  (10.3125 Gb/s <-> 161.133 MHz, 12.890625 Gb/s <-> 201.416 MHz)")

def capture(b, timeout=2.0):
    ctl = b.rd(R["lctl"]); b.wr(R["lctl"], ctl ^ (1 << 12))
    t0 = time.time()
    while (b.rd(R["lstat"]) >> 20) & 0xF != 0xF and time.time() - t0 < timeout: time.sleep(0.01)
    done = (b.rd(R["lstat"]) >> 20) & 0xF
    lanes = []
    for i in range(4):
        base = R["cap"] + i * R["capstride"]
        w = [b.rd(base + 4 * k) for k in range(NBLK * 4)]
        lanes.append([w[4*k] | w[4*k+1] << 32 | w[4*k+2] << 64 | w[4*k+3] << 96 for k in range(NBLK)])
    return done, lanes

def descramble(bits):
    """10GBASE-R self-synchronising descrambler 1 + x^39 + x^58 over a list of payload bits (in order)."""
    out = []; st = 0
    for x in bits:
        out.append(x ^ (st >> 38 & 1) ^ (st >> 57 & 1)); st = (st << 1 | x) & ((1 << 58) - 1)
    return out

MODE = "blocksync"          # set from the sysid: 0xCA7A0003 block synchroniser (66-bit words), 0xCA7A0004 raw 64-bit words
def serial_bits(words, msb_first=False):
    """blocksync: sync header [65:64] (bit 65 first), then payload [63:0] LSB first.  raw: 64 bits per word, LSB first
    (or MSB first when msb_first; the analysis tries both)."""
    bits = []
    for w in words:
        if MODE == "blocksync":
            bits.append(w >> 65 & 1); bits.append(w >> 64 & 1); bits.extend((w >> k) & 1 for k in range(64))
        else:
            bits.extend((w >> k) & 1 for k in (range(63, -1, -1) if msb_first else range(64)))
    return bits

def run_lengths(bits):
    runs = []; run = 1
    for k in range(1, len(bits)):
        if bits[k] == bits[k - 1]: run += 1
        else: runs.append(run); run = 1
    runs.append(run)
    return runs

def period_estimate(runs):
    """Dominant bit period in samples from the run-length histogram: the most common short run is ~1 UI of the sender
    (for 64b/66b idle-like data most runs are 1..3 UI). Returns (histogram top 6, shortest common run)."""
    h = collections.Counter(runs)
    top = h.most_common(6)
    common = [r for r, c in h.items() if c >= 0.05 * len(runs)]
    return top, (min(common) if common else None)

def decode_blocks(chunks, ctrl_first_bit):
    """chunks: 66-bit serial chunks starting at the sync header. A block is control when its first header bit == ctrl_first_bit."""
    payload = [bit for c in chunks for bit in c[2:]]
    des = descramble(payload)
    types = collections.Counter(); examples = {}
    for k, c in enumerate(chunks):
        if k < 2: continue                                  # descrambler needs 58 bits of history
        val = sum(bit << m for m, bit in enumerate(des[64 * k: 64 * k + 64]))
        key = ("C", val & 0xFF) if c[0] == ctrl_first_bit else ("D", None)
        types[key] += 1; examples.setdefault(key, val)
    known = sum(cnt for (kind, bt), cnt in types.items() if kind == "C" and bt in BLOCK_TYPES)
    zeros = sum(1 for k, c in enumerate(chunks) if k >= 2 and c[0] == ctrl_first_bit
                for bit in des[64 * k + 8: 64 * k + 64] if bit == 0)      # idle control blocks are mostly zero
    return types, examples, (known, zeros)

def analyse(i, words, blk_locked):
    wbits = 66 if MODE == "blocksync" else 64
    blocks = [w & ((1 << wbits) - 1) for w in words]
    upper = collections.Counter(w >> wbits for w in words)
    distinct = len(set(blocks))
    ones = sum(bin(blk & ((1 << 64) - 1)).count("1") for blk in blocks) / (64.0 * NBLK)
    bits = serial_bits(blocks)
    trans = sum(bits[k] != bits[k + 1] for k in range(len(bits) - 1)) / (len(bits) - 1)
    runs = run_lengths(bits)
    print(f"lane {i}: blk_lock={int(blk_locked)} distinct words {distinct}/{NBLK}  ones {ones:.3f}  transitions/bit {trans:.3f}  "
          f"max run {max(runs)}  runs>=20: {sum(r >= 20 for r in runs)}  upper[127:{wbits}] values: {len(upper)}" +
          ("" if upper == collections.Counter({0: NBLK}) else f" e.g. {[hex(u) for u in list(upper)[:3]]}"))
    top, ui = period_estimate(runs)
    print(f"   run-length histogram (len: count) {' '.join(f'{r}:{c}' for r, c in top)}  -> shortest common run {ui} samples"
          + (f" ~ {10312.5 / ui / 1000:.3f} Gb/s if sampled at 10.3125" if ui else ""))
    if MODE == "blocksync":
        hdr = collections.Counter(blk >> 64 for blk in blocks)
        print(f"   sync header field [65:64]: 01={hdr[1]} 10={hdr[2]} 00={hdr[0]} 11={hdr[3]}   (expect only 01/10 when block-locked)")
    if distinct <= 2:
        print("   -> static input (no signal, or CDR not locked and stuck)"); return
    best = (0, -1, False)
    for msb in ((False,) if MODE == "blocksync" else (False, True)):
        bb = bits if not msb else serial_bits(blocks, True)
        for p in range(66):
            ok = sum(bb[q] != bb[q + 1] for q in range(p, len(bb) - 1, 66))
            if ok > best[1]: best = (p, ok, msb)
    p, ok, msb = best
    if msb: bits = serial_bits(blocks, True)
    n = len(range(p, len(bits) - 1, 66))
    print(f"   64b/66b framing search: best offset {p} ({'MSB' if msb else 'LSB'} first) with {ok}/{n} valid headers ({100.0 * ok / n:.1f}%)")
    if ok < 0.9 * n:
        print("   -> not 64b/66b at this rate (or no lock)"); return
    chunks = [bits[q:q + 66] for q in range(p, len(bits) - 65, 66)]
    cand = []
    for inv in (0, 1):
        ch = [[b ^ inv for b in c] for c in chunks] if inv else chunks
        for cf in (1, 0): cand.append((decode_blocks(ch, cf)[2], inv, cf))
    (known, _), inv, cf = max(cand, key=lambda t: t[0])          # ties (complemented decoding) -> first = normal polarity
    types, examples, _ = decode_blocks([[b ^ inv for b in c] for c in chunks] if inv else chunks, cf)
    print(f"   polarity {'INVERTED' if inv else 'normal'}, control-block header read as {'10' if cf == 1 else '01'} "
          f"(first bit {cf}); {known} blocks with known block types")
    for key, cnt in types.most_common(8):
        kind, bt = key; v = examples[key]
        if kind == "C":
            extra = ""
            if bt == 0x4B:
                d1, d2, d3, o = v >> 8 & 0xFF, v >> 16 & 0xFF, v >> 24 & 0xFF, v >> 32 & 0xF
                extra = f"  O={o:x} D1..3={d1:02x} {d2:02x} {d3:02x} " + {1: "(Local Fault)", 2: "(Remote Fault)"}.get(d3, "")
            print(f"     C 0x{bt:02x} {BLOCK_TYPES.get(bt, '?'):16s} x{cnt:4d}  e.g. payload {v:016x}{extra}")
        else:
            print(f"     D      {'data':16s} x{cnt:4d}  e.g. payload {v:016x}")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--watch", action="store_true"); ap.add_argument("--capture", action="store_true"); ap.add_argument("--out")
    ap.add_argument("--ltr", type=lambda s: int(s, 0)); ap.add_argument("--ltd", type=lambda s: int(s, 0))
    ap.add_argument("--capall", type=int, choices=(0, 1)); ap.add_argument("--xreset", action="store_true")
    ap.add_argument("--ledlock", type=int, choices=(0, 1)); ap.add_argument("--raw", action="store_true", help="print first 16 blocks per lane")
    a = ap.parse_args()
    b = Bar0(find_device())
    if b.rd(R["magic"]) != 0xCA7A0001: sys.exit("magic mismatch, wrong bitstream?")
    global MODE
    sid = b.rd(R["sysid"])
    MODE = {0xCA7A0003: "blocksync", 0xCA7A0004: "raw"}.get(sid) or sys.exit(f"unknown sysid 0x{sid:08x}, not a niclisten bitstream")
    print(f"bitstream: niclisten {MODE}")
    ctl = b.rd(R["lctl"])
    if a.ltr is not None: ctl = (ctl & ~(0xF << 4)) | ((a.ltr & 0xF) << 4)
    if a.ltd is not None: ctl = (ctl & ~(0xF << 8)) | ((a.ltd & 0xF) << 8)
    if a.capall is not None: ctl = (ctl & ~(1 << 13)) | (a.capall << 13)
    if a.ledlock is not None: ctl = (ctl & ~(1 << 15)) | (a.ledlock << 15)
    b.wr(R["lctl"], ctl)
    if a.xreset:
        b.wr(R["lctl"], ctl | 1 << 14); time.sleep(0.1); b.wr(R["lctl"], ctl); time.sleep(0.5); print("transceiver reset pulsed")
    while True:
        status(b)
        if a.capture:
            done, lanes = capture(b)
            st = b.rd(R["lstat"])
            print(f"capture done mask {done:04b}")
            for i in range(4):
                if a.raw:
                    for k in range(16): print(f"   [{k:4d}] {lanes[i][k] & ((1 << 66) - 1):017x}")
                analyse(i, lanes[i], (st >> 8 + i) & 1)
                if a.out:
                    with open(f"{a.out}_lane{i}.bin", "wb") as f:
                        for w in lanes[i]: f.write(w.to_bytes(16, "little"))
        if not a.watch: break
        time.sleep(1); print()

if __name__ == "__main__":
    main()
