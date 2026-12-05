#!/usr/bin/env python3
"""Host side of the `qsfp40am` bitstream: soft 40GBASE-R TX (idles + alignment markers), raw 66-bit RX per lane.

  sudo tools/qsfp40am.py                 # locks, recovered clocks, per-lane markers / bad headers / blocks
  sudo tools/qsfp40am.py --watch
  sudo tools/qsfp40am.py --lpbk 0xF      # serial loopback (our own stream comes back), 0 = off
  sudo tools/qsfp40am.py --capture       # capture 1024 blocks per lane, triggered by a marker, then run the
                                         # software 40G PCS: lane map, merge, descramble, block types
  --no-am 0|1 (stop sending markers), --swap-hdr 0|1 / --rev-payload 0|1 (TX bit-order knobs),
  --rx-swap 0|1 (RX header read order), --clear, --xreset, --retimer-rate / --retimer / --qsfp / --scan (I2C bus 1)
Register map: qsfp40am_sys.tcl.
"""
import argparse, collections, importlib.util, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("telemetry", os.path.join(HERE, "telemetry.py"))
t = importlib.util.module_from_spec(spec); spec.loader.exec_module(t)

R = {"magic": 0x10, "sysid": 0x40, "lctl": 0x60, "lstat": 0x70, "freq": 0x80, "am": 0xC0, "bad": 0x100, "blk": 0x140,
     "i2c1": 0x200, "temp": 0x180, "i2c0": 0x300, "cap": 0x10000, "capstride": 0x4000}
NBLK = 1024
MARKERS = {0: (0x90, 0x76, 0x47), 1: (0xF0, 0xC4, 0xE6), 2: (0xC5, 0x65, 0x9B), 3: (0xA2, 0x79, 0x3D)}
BLOCK_TYPES = {0x1E: "C idle/err", 0x2D: "O4+S4", 0x33: "S4", 0x4B: "O0 ordered set", 0x55: "O0+O4", 0x66: "O0+S4", 0x78: "S0 start",
               0x87: "T0", 0x99: "T1", 0xAA: "T2", 0xB4: "T3", 0xCC: "T4", 0xD2: "T5", 0xE1: "T6", 0xFF: "T7"}

def status(b):
    st = b.rd(R["lstat"]); ctl = b.rd(R["lctl"])
    print("lane:            3210")
    for name, sh in (("lockedtoref", 0), ("lockedtodata", 4), ("blk_lock", 8), ("rx_ready", 12), ("cap_done", 20), ("tx_ready", 24)):
        print(f"  {name:13s}  {(st >> sh) & 0xF:04b}")
    print(f"  pll_locked {st >> 28 & 1}  cal_busy {st >> 29 & 1}  ModPrsL {st >> 30 & 1}  loopback {(ctl >> 18) & 0xF:04b}  "
          f"no_am {ctl >> 16 & 1}  swap_hdr {ctl >> 24 & 1}  rev_payload {ctl >> 25 & 1}  rx_swap {ctl >> 26 & 1}  rxinv {(ctl >> 28) & 0xF:04b}  txinv {ctl & 0xF:04b}  lctl 0x{ctl:08x}")
    for i in range(4):
        f = b.rd(R["freq"] + 16 * i); am = b.rd(R["am"] + 16 * i)
        lane_id = am >> 28
        print(f"  lane {i}: rx_clkout {f / 1e6:8.3f} MHz (161.133 = 10.3125G/64, 201.416 = 12.89G/64)   markers {am & 0xFFFFFFF:9d} (last id {lane_id if lane_id < 4 else '-'})"
              f"   bad headers {b.rd(R['bad'] + 16 * i):10d}   blocks {b.rd(R['blk'] + 16 * i):12d}")

def capture(b, trigger=True, timeout=3.0):
    ctl = b.rd(R["lctl"]); ctl = (ctl & ~(1 << 22)) | (int(trigger) << 22); b.wr(R["lctl"], ctl ^ (1 << 12))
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
    out = []; st = 0
    for x in bits:
        out.append(x ^ (st >> 38 & 1) ^ (st >> 57 & 1)); st = (st << 1 | x) & ((1 << 58) - 1)
    return out

def is_am(blk):
    hdr = blk >> 64; m = tuple((blk >> (8 * k)) & 0xFF for k in range(3)); mc = tuple((blk >> (32 + 8 * k)) & 0xFF for k in range(3))
    for lid, mk in MARKERS.items():
        if m == mk and mc == tuple(x ^ 0xFF for x in mk): return lid, hdr
    return None, hdr

def analyse(lanes, rx_swap):
    """Software 40GBASE-R RX on four captures that start at an alignment marker (hardware trigger)."""
    blocks = [[w & ((1 << 66) - 1) for w in L] for L in lanes]
    lane_map = {}
    for i in range(4):
        hdrs = collections.Counter(blk >> 64 for blk in blocks[i])
        lid, hdr = is_am(blocks[i][0])
        ams = [k for k, blk in enumerate(blocks[i]) if is_am(blk)[0] is not None]
        print(f"phys lane {i}: headers 01={hdrs[1]} 10={hdrs[2]} 00={hdrs[0]} 11={hdrs[3]}   first block marker: "
              f"{'lane id %d' % lid if lid is not None else 'none'} (hdr {hdr:02b})   markers at {ams[:4]}")
        if lid is not None: lane_map[lid] = i
    if len(lane_map) != 4:
        print(f"   lane map incomplete ({lane_map}); cannot merge"); return
    print(f"   logical lane -> physical lane: {dict(sorted(lane_map.items()))}")
    # merge round-robin starting right after the markers (block 1 of each lane), logical order
    merged = []
    for k in range(1, NBLK):
        for lid in range(4): merged.append(blocks[lane_map[lid]][k])
    payload = []
    for blk in merged: payload.extend((blk >> m) & 1 for m in range(64))
    des = descramble(payload)
    types = collections.Counter(); ex = {}
    for k, blk in enumerate(merged):
        if k < 1: continue
        hdr = (blk >> 64) & 3
        if rx_swap: hdr = ((hdr & 1) << 1) | (hdr >> 1)
        val = sum(bit << m for m, bit in enumerate(des[64 * k: 64 * k + 64]))
        if hdr == 0b10: key = ("C", val & 0xFF)
        elif hdr == 0b01: key = ("D", None)
        else: key = ("bad", hdr)
        types[key] += 1; ex.setdefault(key, val)
    print("   merged stream after descrambling:")
    for key, cnt in types.most_common(10):
        kind, bt = key; v = ex[key]
        if kind == "C":
            extra = ""
            if bt == 0x4B:
                d1, d2, d3, o = v >> 8 & 0xFF, v >> 16 & 0xFF, v >> 24 & 0xFF, v >> 32 & 0xF
                extra = f"  O={o:x} D1..3={d1:02x} {d2:02x} {d3:02x} " + {1: "(Local Fault)", 2: "(Remote Fault)"}.get(d3, "")
            print(f"     C 0x{bt:02x} {BLOCK_TYPES.get(bt, '?'):16s} x{cnt:5d}  e.g. {v:016x}{extra}")
        elif kind == "D": print(f"     D      {'data':16s} x{cnt:5d}  e.g. {v:016x}")
        else: print(f"     bad header {bt:02b}            x{cnt:5d}")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--watch", action="store_true"); ap.add_argument("--capture", action="store_true"); ap.add_argument("--raw", action="store_true")
    ap.add_argument("--no-trigger", action="store_true", help="capture immediately instead of waiting for a marker")
    ap.add_argument("--lpbk", type=lambda s: int(s, 0)); ap.add_argument("--rxinv", type=lambda s: int(s, 0), help="RX polarity invert lane mask"); ap.add_argument("--txinv", type=lambda s: int(s, 0), help="TX polarity invert lane mask"); ap.add_argument("--clear", action="store_true"); ap.add_argument("--xreset", action="store_true")
    ap.add_argument("--ltr", type=lambda s: int(s, 0)); ap.add_argument("--ltd", type=lambda s: int(s, 0))
    for name, bit in (("no-am", 16), ("swap-hdr", 24), ("rev-payload", 25), ("rx-swap", 26), ("capall", 13), ("ledlock", 15)):
        ap.add_argument("--" + name, type=int, choices=(0, 1), dest=name.replace("-", "_"))
    ap.add_argument("--retimer", action="store_true"); ap.add_argument("--retimer-rate", choices=("10.3125", "10.9375", "12.5", "bypass", "retimed"))
    ap.add_argument("--qsfp", action="store_true"); ap.add_argument("--scan", action="store_true")
    a = ap.parse_args()
    b = t.Bar0(t.find_device())
    if b.rd(R["magic"]) != 0xCA7A0001: sys.exit("magic mismatch")
    if b.rd(R["sysid"]) not in (0xCA7A0007, 0xCA7A0009): sys.exit(f"sysid 0x{b.rd(R['sysid']):08x}: not the qsfp40am/nic40am bitstream")
    print("bitstream:", "nic40am (NIC lanes, 12.89 Gb/s)" if b.rd(R["sysid"]) == 0xCA7A0009 else "qsfp40am (QSFP lanes, 10.3125 Gb/s)")
    ctl = b.rd(R["lctl"])
    if a.ltr is not None: ctl = (ctl & ~(0xF << 4)) | ((a.ltr & 0xF) << 4)
    if a.ltd is not None: ctl = (ctl & ~(0xF << 8)) | ((a.ltd & 0xF) << 8)
    if a.lpbk is not None: ctl = (ctl & ~(0xF << 18)) | ((a.lpbk & 0xF) << 18)
    if a.rxinv is not None: ctl = (ctl & ~(0xF << 28)) | ((a.rxinv & 0xF) << 28)
    if a.txinv is not None: ctl = (ctl & ~0xF) | (a.txinv & 0xF)
    for name, bit in (("no_am", 16), ("swap_hdr", 24), ("rev_payload", 25), ("rx_swap", 26), ("capall", 13), ("ledlock", 15)):
        v = getattr(a, name)
        if v is not None: ctl = (ctl & ~(1 << bit)) | (v << bit)
    if a.clear: ctl ^= 1 << 17
    b.wr(R["lctl"], ctl)
    if a.xreset:
        b.wr(R["lctl"], ctl | 1 << 14); time.sleep(0.1); b.wr(R["lctl"], ctl); time.sleep(0.5); print("transceiver reset pulsed")
    if a.retimer or a.retimer_rate or a.qsfp or a.scan:
        t.BUS = 1; i2c = t.I2C(b, R["i2c1"], clk_hz=100_000_000)  # peripherals sit in the clk_u59 domain
        if a.scan: print("bus 1:", " ".join(f"0x{x:02x}" for x in range(8, 0x78) if i2c.probe(x)))
        if a.retimer or a.retimer_rate: t.retimer(i2c, a.retimer_rate)
        if a.qsfp: t.qsfp_dump(b, i2c, present=(b.rd(R["lstat"]) >> 30) & 1)
        return
    while True:
        status(b)
        if a.capture:
            done, lanes = capture(b, trigger=not a.no_trigger); print(f"capture done mask {done:04b}")
            if a.raw:
                for i in range(4):
                    for k in range(6): w = lanes[i][k]; print(f"   lane {i} [{k}] {w & ((1 << 66) - 1):017x} blk_lock {w >> 66 & 1} dv {w >> 67 & 1} am {w >> 68 & 1} id {w >> 69 & 0xF}")
            if done == 0xF: analyse(lanes, (b.rd(R["lctl"]) >> 26) & 1)
            else: print("   not all lanes captured (no marker seen on some lane?)")
        if not a.watch: break
        time.sleep(1); print()

if __name__ == "__main__":
    main()
