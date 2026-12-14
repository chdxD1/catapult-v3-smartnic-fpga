#!/usr/bin/env python3
"""DDR4 bring-up tool for the `ddr4` bitstream on the Catapult v3 card (BAR0, sysfs mmap).

  sudo tools/ddr4.py                         # status of both channels
  sudo tools/ddr4.py --recal                 # reset both EMIFs (always both) and wait for the new calibration
  sudo tools/ddr4.py --test                  # one pass over all of both channels (hash pattern)
  sudo tools/ddr4.py --test --passes 10 --chan top
  sudo tools/ddr4.py --test --mode fixed --pattern 0x55555555
  sudo tools/ddr4.py --test --write-only ; sleep 600 ; sudo tools/ddr4.py --test --read-only    # retention
  sudo tools/ddr4.py --selftest              # checks the tester itself: peek/poke, pattern model, error detection
  sudo tools/ddr4.py --random 20000000       # random write rate (what a pixel flood needs)
  sudo tools/ddr4.py --chan bot --peek 0x123
  sudo tools/ddr4.py --chan bot --poke 0x123 0xdeadbeef...   # 576-bit value

A channel has 2^25 words of 576 bits (2.25 GiB). Bit i of a word is data line i % 72 in transfer i // 72 of the
8-transfer burst. Register maps: ddr4_sys.tcl (BAR0) and ddrtest.v (per channel).
"""
import argparse, os, random, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import telemetry as T

SYSID = 0xCA7A0030
R_SYSID, R_TEMP, R_DDRCTL, R_DDRSTAT = 0x40, 0x60, 0x70, 0x80
CHAN = {"top": (0x1000, 0), "bot": (0x1800, 1)}          # register base, byte in ddrstat
ID, CMD, STATUS, CFG, ADDR, START, END, SEED, PATTERN = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C, 0x20
PASSES, ERRS, ERRADDR, CUR, WCYC, RCYC, FREQ, WBUF, RBUF, ERRMASK = 0x24, 0x28, 0x2C, 0x30, 0x34, 0x38, 0x3C, 0x40, 0x100, 0x180
COUNT, BE = 0x90, 0x94
CMD_TEST, CMD_POKE, CMD_PEEK, CMD_STOP = 1, 2, 4, 8
ST_BUSY, ST_RUN, ST_READ, ST_ERR, ST_CAL, ST_FAIL, ST_URST, ST_ALIVE = (1 << i for i in range(8))
CFG_SKIP_WR, CFG_SKIP_RD, CFG_REPEAT, CFG_STOP_ERR, CFG_RANDOM, CFG_LANE = 0x10, 0x20, 0x40, 0x80, 0x100, 0x200
MODES = {"hash": 0, "fixed": 1, "alt": 2}
NWORDS, WORD_BITS, WORD_BYTES, NW = 1 << 25, 576, 72, 18
CCLK_HZ = 250e6
M32 = 0xFFFFFFFF


def xorshift32(x):
    x ^= (x << 13) & M32
    x ^= x >> 17
    x ^= (x << 5) & M32
    return x

LANE = []
_v = 0x9E3779B9
for _ in range(NW):
    _v = xorshift32(_v)
    LANE.append(_v)

def pattern(addr, seed, mode=0, fixed=0):
    """The 576-bit word the tester writes to `addr` (same function as in ddrtest.v)."""
    v = 0
    for w in range(NW):
        if mode == 0:
            rot = ((addr << w) | (addr >> (32 - w))) & M32 if w else addr
            x = xorshift32(rot ^ LANE[w] ^ (seed & M32))
        else:
            x = fixed ^ (M32 if (mode & 2) and (addr & 1) else 0)
        v |= x << (32 * w)
    return v


class Channel:
    def __init__(self, bar, name):
        self.b, self.name = bar, name
        self.base, self.idx = CHAN[name]
    def rd(self, off): return self.b.rd(self.base + off)
    def wr(self, off, v): self.b.wr(self.base + off, v)
    def stat(self): return (self.b.rd(R_DDRSTAT) >> (8 * self.idx)) & 0xFF
    def calibrated(self): return self.stat() & 0x13 == 0x11          # cal ok, not failed, clock alive
    def freq(self): return self.rd(FREQ) * 512 * CCLK_HZ / (1 << 24)
    def busy(self): return bool(self.rd(STATUS) & ST_BUSY)
    def wait(self, timeout=60):
        t0 = time.time()
        while self.busy():
            if time.time() - t0 > timeout: sys.exit(f"{self.name}: command did not finish in {timeout} s")
            time.sleep(0.0005)
    def big(self, off):
        return sum(self.rd(off + 4 * w) << (32 * w) for w in range(NW))
    def poke(self, addr, value, lanes=(1 << NW) - 1):
        """Write a word; `lanes` selects which of its 18 32-bit words are written (byte enables)."""
        for w in range(NW): self.wr(WBUF + 4 * w, (value >> (32 * w)) & M32)
        self.wr(BE, lanes); self.wr(ADDR, addr); self.wr(CMD, CMD_POKE); self.wait()
        self.wr(BE, (1 << NW) - 1)
    def peek(self, addr):
        self.wr(ADDR, addr); self.wr(CMD, CMD_PEEK); self.wait()
        return self.big(RBUF)
    def start(self, cfg, seed=0, fixed=0, first=0, last=NWORDS - 1):
        self.wr(CFG, cfg); self.wr(SEED, seed); self.wr(PATTERN, fixed); self.wr(START, first); self.wr(END, last)
        self.wr(CMD, CMD_TEST)
    def result(self):
        return {"passes": self.rd(PASSES), "errs": self.rd(ERRS), "erraddr": self.rd(ERRADDR), "wcyc": self.rd(WCYC),
                "rcyc": self.rd(RCYC), "mask": self.big(ERRMASK), "data": self.big(RBUF)}


def open_card():
    b = T.Bar0(T.find_device())
    sysid = b.rd(R_SYSID)
    if sysid != SYSID:                       # reads of registers another bitstream does not have can hang the bus
        sys.exit(f"sysid 0x{sysid:08x}: not the ddr4 bitstream (0x{SYSID:08x})")
    return b


def show_status(b, chans):
    t = b.rd(R_TEMP) & 0x3FF
    print(f"sysid 0x{b.rd(R_SYSID):08x}  uptime {b.rd(0x20)} s  die {t * 693 / 1024 - 265:.1f} C  ddrctl 0x{b.rd(R_DDRCTL):02x}")
    for c in chans:
        s = c.stat()
        cal = "FAILED" if s & 2 else "ok" if s & 1 else "running/none"
        line = f"{c.name}: calibration {cal}, user reset {'released' if s & 8 else 'asserted'}, user clock {'alive' if s & 16 else 'dead'}"
        if s & 16:
            st = c.rd(STATUS)
            line += f" {c.freq() / 1e6:.2f} MHz, id 0x{c.rd(ID):08x}, status 0x{st:02x}"
            line += " (busy)" if st & ST_BUSY else ""
        print(line)


def recal(b, chans, timeout=20):
    bits = 1                                  # one reset for both EMIFs (shared calibration processor)
    ctl = b.rd(R_DDRCTL)
    b.wr(R_DDRCTL, ctl | bits); time.sleep(0.2)
    b.wr(R_DDRCTL, ctl & ~bits); t0 = time.time()
    pending = list(chans)
    while pending and time.time() - t0 < timeout:
        for c in list(pending):
            s = c.stat()
            if s & 3:
                print(f"{c.name}: calibration {'FAILED' if s & 2 else 'ok'} after {time.time() - t0:.2f} s")
                pending.remove(c)
        time.sleep(0.01)
    for c in pending: print(f"{c.name}: no calibration result after {timeout} s")
    time.sleep(0.3)                           # frequency meter window
    return all(c.calibrated() for c in chans)


def describe_errors(c, r, seed, mode, fixed):
    """Explain a failing test: which data lines, which transfers, first failing word against the model."""
    mask = r["mask"]
    lines = [0] * 72
    for i in range(WORD_BITS):
        if mask >> i & 1: lines[i % 72] += 1
    bad = [d for d in range(72) if lines[d]]
    lanes = sorted({d // 8 for d in bad})
    print(f"  {c.name}: {r['errs']} failing words; data lines with errors: {len(bad)}/72, byte lanes {lanes}")
    print("    DQ: " + " ".join(f"{d}({lines[d]}/8)" for d in bad[:36]) + (" ..." if len(bad) > 36 else ""))
    exp = pattern(r["erraddr"], seed, mode, fixed)
    diff = exp ^ r["data"]
    print(f"    first failing word 0x{r['erraddr']:07x}: {bin(diff).count('1')} bits differ from the pattern of this pass")
    for s in range(8):
        d = (diff >> (72 * s)) & ((1 << 72) - 1)
        if d: print(f"      transfer {s}: read {(r['data'] >> (72 * s)) & ((1 << 72) - 1):018x} expected {(exp >> (72 * s)) & ((1 << 72) - 1):018x}")


def run_test(chans, a):
    mode, fixed = MODES[a.mode], a.pattern
    cfg = mode | (CFG_SKIP_WR if a.read_only else 0) | (CFG_SKIP_RD if a.write_only else 0) | (CFG_STOP_ERR if a.stop_on_error else 0)
    words = a.end - a.start + 1
    total = {c.name: 0 for c in chans}
    p = 0
    try:
        while a.loop or p < a.passes:
            seed = a.seed + p
            for c in chans: c.start(cfg, seed, fixed, a.start, a.end)
            t0 = time.time()
            while any(c.busy() for c in chans):
                if sys.stdout.isatty():
                    prog = " ".join(f"{c.name} {'rd' if c.rd(STATUS) & ST_READ else 'wr'} {100 * (c.rd(CUR) - a.start) / words:3.0f}%" for c in chans)
                    print(f"\r  pass {p}: {prog}", end="", flush=True)
                time.sleep(0.02)
                if time.time() - t0 > 600: sys.exit("\ntest did not finish in 600 s")
            if sys.stdout.isatty(): print("\r" + " " * 60 + "\r", end="")
            for c in chans:
                r, f = c.result(), c.freq()
                rate = lambda cyc: f"{words * WORD_BYTES / (cyc / f) / 1e6:.0f} MB/s ({100 * words / cyc:.0f} % of the clock cycles)" if cyc else "-"
                print(f"pass {p} {c.name}: seed 0x{seed:x} {words} words ({words * WORD_BYTES / 2**30:.2f} GiB)  errors {r['errs']}  "
                      f"write {rate(r['wcyc'])}  read {rate(r['rcyc'])}")
                total[c.name] += r["errs"]
                if r["errs"]: describe_errors(c, r, seed, mode, fixed)
            p += 1
    except KeyboardInterrupt:
        for c in chans: c.wr(CMD, CMD_STOP)
        for c in chans: c.wait()
        print("\nstopped")
    print("RESULT: " + ", ".join(f"{n} {'PASS' if e == 0 else f'FAIL ({e} failing words)'}" for n, e in total.items()) + f" after {p} passes")
    return not any(total.values())


def selftest(chans):
    """Check the tester through its second path: peek/poke against the full-speed engine and the pattern model."""
    ok = True
    rnd = random.Random(1)
    for c in chans:
        # 1. host-written random data at the corners and at random addresses
        addrs = [0, 1, NWORDS - 1, NWORDS // 2] + [rnd.randrange(NWORDS) for _ in range(60)]
        data = {a: rnd.getrandbits(WORD_BITS) for a in addrs}
        for a, d in data.items(): c.poke(a, d)
        bad = [a for a, d in data.items() if c.peek(a) != d]
        print(f"{c.name}: poke/peek of {len(data)} random words: {'ok' if not bad else f'{len(bad)} MISMATCHES, first at 0x{bad[0]:x}'}")
        ok &= not bad
        # 2. walking one over all 576 bits of one word (every data line in every transfer on its own)
        a = rnd.randrange(NWORDS); badbits = []
        for i in range(WORD_BITS):
            c.poke(a, 1 << i)
            if c.peek(a) != 1 << i: badbits.append(i)
        print(f"{c.name}: walking one over 576 bits: {'ok' if not badbits else 'BAD bits ' + str(badbits[:20])}")
        ok &= not badbits
        # 3. engine writes a region, the host reads samples and compares with the software model of the pattern
        first, last, seed = 0x100000, 0x10FFFF, 0xC0FFEE
        c.start(CFG_SKIP_RD, seed, 0, first, last); c.wait()
        sample = [first, last] + [rnd.randrange(first, last + 1) for _ in range(30)]
        bad = [a for a in sample if c.peek(a) != pattern(a, seed)]
        print(f"{c.name}: engine pattern against the software model, {len(sample)} words: {'ok' if not bad else f'{len(bad)} MISMATCHES'}")
        ok &= not bad
        # 4. the engine's checker: clean read pass, then one bit flipped by the host must be found exactly
        c.start(CFG_SKIP_WR, seed, 0, first, last); c.wait(); r = c.result()
        clean = r["errs"] == 0
        a, bit = rnd.randrange(first, last + 1), rnd.randrange(WORD_BITS)
        c.poke(a, pattern(a, seed) ^ (1 << bit))
        c.start(CFG_SKIP_WR, seed, 0, first, last); c.wait(); r = c.result()
        found = r["errs"] == 1 and r["erraddr"] == a and r["mask"] == 1 << bit and r["data"] == pattern(a, seed) ^ (1 << bit)
        print(f"{c.name}: checker: clean region {'ok' if clean else 'ERRORS'}, injected bit {bit} at 0x{a:x} {'found' if found else 'NOT reported correctly: ' + str({k: hex(v) for k, v in r.items()})}")
        ok &= clean and found
        # 5. byte enables: a write of selected 32-bit words leaves the others alone
        a = rnd.randrange(NWORDS); old, new, bad = rnd.getrandbits(WORD_BITS), rnd.getrandbits(WORD_BITS), 0
        for lanes in [1 << w for w in range(NW)] + [rnd.getrandbits(NW) for _ in range(20)]:
            c.poke(a, old); c.poke(a, new, lanes)
            m = sum(M32 << (32 * w) for w in range(NW) if lanes >> w & 1)
            bad += c.peek(a) != (old & ~m) | (new & m)
        print(f"{c.name}: writes with byte enables, {NW + 20} lane masks: {'ok' if not bad else f'{bad} WRONG'}")
        ok &= not bad
    print("SELFTEST " + ("PASS" if ok else "FAIL"))
    return ok


def bench_random(chans, a):
    """Random write rate: COUNT writes to random words of a region, alone and on all channels at once."""
    n = a.random
    for span_bits, what in ((25, "whole channel"), (17, "2^17 words (a 1080p canvas of 32-bit pixels is 115200)"), (7, "2^7 words (one row per bank)")):
        for cfg, kind in ((CFG_RANDOM, "full words"), (CFG_RANDOM | CFG_LANE, "one 32-bit word each")):
            for group in ([c] for c in chans) if len(chans) > 1 and span_bits == 17 else ():
                for c in group: c.wr(COUNT, n); c.start(cfg, 12345, 0, 0, (1 << span_bits) - 1)
                for c in group: c.wait(120)
                print(f"  {group[0].name} alone, {what}, {kind}: {n / (group[0].rd(WCYC) / group[0].freq()) / 1e6:.1f} M writes/s")
            for c in chans: c.wr(COUNT, n); c.start(cfg, 12345 + c.idx, 0, 0, (1 << span_bits) - 1)
            for c in chans: c.wait(120)
            rates = [n / (c.rd(WCYC) / c.freq()) / 1e6 for c in chans]
            print(f"{'+'.join(c.name for c in chans)}, {what}, {kind}: " + " + ".join(f"{r:.1f}" for r in rates) + f" = {sum(rates):.1f} M writes/s")
    return True


def check_random(chans, n=1_000_000, span_bits=12):
    """Correctness of the random write benchmark: n single-lane writes into a small zeroed region, then every word
    is read back and compared with a software replay of the same write sequence (last write to a lane wins)."""
    ok = True
    mask, seed = (1 << span_bits) - 1, 4711
    seq, x = [], seed | 1
    for i in range(n):
        seq.append(x)
        x = xorshift32(x)
    for c in chans:
        c.start(1 | CFG_SKIP_RD, 0, 0, 0, mask); c.wait()                   # zero the region (mode fixed, pattern 0)
        c.wr(COUNT, n); c.start(CFG_RANDOM | CFG_LANE, seed, 0, 0, mask); c.wait()
        mem = [c.peek(a) for a in range(mask + 1)]
        best = None
        for first in range(NW):                                             # the lane rotation continues from earlier runs
            model = {}
            for i, x in enumerate(seq): model[(x & mask, (first + i) % NW)] = x
            bad = sum(mem[a] != sum(model.get((a, w), 0) << (32 * w) for w in range(NW)) for a in range(mask + 1))
            if best is None or bad < best: best = bad
            if bad == 0: break
        print(f"{c.name}: {n} random single-lane writes into {mask + 1} words at full speed, read back: {'ok' if not best else f'{best} words WRONG'}")
        ok &= not best
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--chan", choices=["top", "bot", "both"], default="both")
    ap.add_argument("--recal", action="store_true", help="reset the EMIF(s) and wait for calibration")
    ap.add_argument("--test", action="store_true", help="run the pattern test in the FPGA")
    ap.add_argument("--selftest", action="store_true", help="check tester, peek/poke and error detection")
    ap.add_argument("--random", type=int, metavar="N", help="random write benchmark with N writes per run (destroys memory contents)")
    ap.add_argument("--passes", type=int, default=1)
    ap.add_argument("--loop", action="store_true", help="passes until Ctrl-C")
    ap.add_argument("--mode", choices=list(MODES), default="hash")
    ap.add_argument("--pattern", type=lambda s: int(s, 0), default=0x55555555, help="data word of modes fixed / alt")
    ap.add_argument("--seed", type=lambda s: int(s, 0), default=1)
    ap.add_argument("--start", type=lambda s: int(s, 0), default=0, help="first word")
    ap.add_argument("--end", type=lambda s: int(s, 0), default=NWORDS - 1, help="last word")
    ap.add_argument("--write-only", action="store_true")
    ap.add_argument("--read-only", action="store_true")
    ap.add_argument("--stop-on-error", action="store_true")
    ap.add_argument("--peek", type=lambda s: int(s, 0), metavar="WORD")
    ap.add_argument("--poke", nargs=2, type=lambda s: int(s, 0), metavar=("WORD", "VALUE"))
    a = ap.parse_args()
    if not 0 <= a.start <= a.end < NWORDS: sys.exit("need 0 <= start <= end < 2^25")

    b = open_card()
    chans = [Channel(b, n) for n in (("top", "bot") if a.chan == "both" else (a.chan,))]
    ok = True
    if a.recal: ok &= recal(b, chans)
    work = a.test or a.selftest or a.random or a.peek is not None or a.poke
    if not work:
        show_status(b, chans)
        return 0 if ok else 1
    for c in chans:
        if not c.calibrated(): sys.exit(f"{c.name}: not calibrated (ddrstat 0x{c.stat():02x}); try --recal")
        if c.busy(): sys.exit(f"{c.name}: busy (a test is running? stop it with Ctrl-C in its tool, or --recal)")
    if a.poke:
        for c in chans: c.poke(a.poke[0], a.poke[1])
    if a.peek is not None:
        for c in chans:
            v = c.peek(a.peek)
            print(f"{c.name} word 0x{a.peek:07x}: 0x{v:0144x}")
            for s in range(8): print(f"  transfer {s}: DQ[71:0] = {(v >> (72 * s)) & ((1 << 72) - 1):018x}")
    if a.selftest: ok &= selftest(chans)
    if a.random: ok &= check_random(chans) and bench_random(chans, a)
    if a.test: ok &= run_test(chans, a)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
