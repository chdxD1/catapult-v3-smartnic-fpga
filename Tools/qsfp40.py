#!/usr/bin/env python3
"""Host side of the `qsfp40` bitstream: four 10GBASE-R lanes on the QSFP port (through the DS250DF810 retimer).

  sudo tools/qsfp40.py                  # lock / block-lock / hi-BER status, recovered clocks, XGMII counters
  sudo tools/qsfp40.py --watch
  sudo tools/qsfp40.py --lpbk 0xF       # serial loopback TX->RX inside the transceiver (cable-less self test), 0 = off
  sudo tools/qsfp40.py --retimer-rate 10.3125 | --retimer | --qsfp   (I2C bus 1 through this bitstream)
  sudo tools/qsfp40.py --capture        # 1024 XGMII words per lane with a block-type summary
  --clear (counters), --xreset, --ltr/--ltd MASK, --capall 0|1, --ledlock 0|1
Register map: qsfp40_sys.tcl.
"""
import argparse, collections, importlib.util, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("telemetry", os.path.join(HERE, "telemetry.py"))
t = importlib.util.module_from_spec(spec); spec.loader.exec_module(t)

R = {"magic": 0x10, "sysid": 0x40, "lctl": 0x60, "lstat": 0x70, "freq": 0x80, "sop": 0xC0, "err": 0x100, "idle": 0x140,
     "i2c1": 0x200, "cap": 0x10000, "capstride": 0x4000}
NBLK = 1024
XG = {0x07: "I idle", 0xFB: "S start", 0xFD: "T terminate", 0xFE: "E error", 0x9C: "Q sequence OS", 0x5C: "Fsig OS", 0x1C: "? 1C"}

def status(b):
    st = b.rd(R["lstat"]); ctl = b.rd(R["lctl"])
    print("lane:            3210")
    for name, sh in (("lockedtoref", 0), ("lockedtodata", 4), ("blk_lock", 8), ("rx_ready", 12), ("hi_ber", 16), ("cap_done", 20), ("tx_ready", 24)):
        print(f"  {name:13s}  {(st >> sh) & 0xF:04b}")
    print(f"  pll_locked {st >> 28 & 1}  pll_cal_busy {st >> 29 & 1}  QSFP ModPrsL {st >> 30 & 1} ({'module present' if not st >> 30 & 1 else 'no module'})"
          f"  loopback {(ctl >> 18) & 0xF:04b}  lctl 0x{ctl:08x}")
    for i in range(4):
        f = b.rd(R["freq"] + 16 * i)
        print(f"  lane {i}: rx_clkout {f / 1e6:9.3f} MHz (257.813 = 10.3125G/40 expected)   frames {b.rd(R['sop'] + 16 * i):10d}   "
              f"errors {b.rd(R['err'] + 16 * i):10d}   idle words {b.rd(R['idle'] + 16 * i):12d}")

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

def analyse(i, words, raw):
    kinds = collections.Counter(); ex = {}
    for w in words:
        d, c = w & ((1 << 64) - 1), (w >> 64) & 0xFF
        if c == 0: key = "data"
        elif c == 0xFF and d == 0x0707070707070707: key = "idle"
        else:
            key = "ctrl " + " ".join(f"{(d >> 8*k) & 0xFF:02x}{'c' if c >> k & 1 else ''}" for k in range(8))
        kinds[key] += 1; ex.setdefault(key, w)
    blk = sum((w >> 72) & 1 for w in words); hb = sum((w >> 73) & 1 for w in words); dv = sum((w >> 74) & 1 for w in words)
    print(f"lane {i}: {len(words)} words, blk_lock in {blk}, hi_ber in {hb}, data_valid in {dv}")
    for key, cnt in kinds.most_common(8):
        w = ex[key]; d, c = w & ((1 << 64) - 1), (w >> 64) & 0xFF
        print(f"   {key:48s} x{cnt:5d}   e.g. data {d:016x} ctrl {c:08b}")
    if raw:
        for k in range(12):
            w = words[k]; print(f"   [{k:4d}] data {w & ((1 << 64) - 1):016x} ctrl {(w >> 64) & 0xFF:08b} rx_control {(w >> 76) & 0xFFFFF:05x}")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--watch", action="store_true"); ap.add_argument("--capture", action="store_true"); ap.add_argument("--raw", action="store_true")
    ap.add_argument("--lpbk", type=lambda s: int(s, 0)); ap.add_argument("--clear", action="store_true"); ap.add_argument("--xreset", action="store_true")
    ap.add_argument("--ltr", type=lambda s: int(s, 0)); ap.add_argument("--ltd", type=lambda s: int(s, 0))
    ap.add_argument("--capall", type=int, choices=(0, 1)); ap.add_argument("--ledlock", type=int, choices=(0, 1))
    ap.add_argument("--retimer", action="store_true"); ap.add_argument("--retimer-rate", choices=("10.3125", "10.9375", "12.5", "bypass", "retimed"))
    ap.add_argument("--qsfp", action="store_true"); ap.add_argument("--scan", action="store_true")
    a = ap.parse_args()
    b = t.Bar0(t.find_device())
    if b.rd(R["magic"]) != 0xCA7A0001: sys.exit("magic mismatch")
    if b.rd(R["sysid"]) != 0xCA7A0005: sys.exit(f"sysid 0x{b.rd(R['sysid']):08x}: not the qsfp40 bitstream")
    ctl = b.rd(R["lctl"])
    if a.ltr is not None: ctl = (ctl & ~(0xF << 4)) | ((a.ltr & 0xF) << 4)
    if a.ltd is not None: ctl = (ctl & ~(0xF << 8)) | ((a.ltd & 0xF) << 8)
    if a.capall is not None: ctl = (ctl & ~(1 << 13)) | (a.capall << 13)
    if a.ledlock is not None: ctl = (ctl & ~(1 << 15)) | (a.ledlock << 15)
    if a.lpbk is not None: ctl = (ctl & ~(0xF << 18)) | ((a.lpbk & 0xF) << 18)
    if a.clear: ctl ^= 1 << 17
    b.wr(R["lctl"], ctl)
    if a.xreset:
        b.wr(R["lctl"], ctl | 1 << 14); time.sleep(0.1); b.wr(R["lctl"], ctl); time.sleep(0.5); print("transceiver reset pulsed")
    if a.retimer or a.retimer_rate or a.qsfp or a.scan:
        t.BUS = 1
        i2c = t.I2C(b, R["i2c1"])
        if a.scan: print("bus 1:", " ".join(f"0x{x:02x}" for x in range(8, 0x78) if i2c.probe(x)))
        if a.retimer or a.retimer_rate: t.retimer(i2c, a.retimer_rate)
        if a.qsfp: t.qsfp_dump(b, i2c, present=(b.rd(R["lstat"]) >> 30) & 1)
        return
    while True:
        status(b)
        if a.capture:
            done, lanes = capture(b); print(f"capture done mask {done:04b}")
            for i in range(4): analyse(i, lanes[i], a.raw)
        if not a.watch: break
        time.sleep(1); print()

if __name__ == "__main__":
    main()
