#!/usr/bin/env python3
"""Host side of the `nicprbs` bitstream: PRBS to/from the ConnectX-4 Lx lanes.

  sudo tools/nic_prbs.py                      # locks, rx_clkout, per-lane PRBS error counters -> BER
  sudo tools/nic_prbs.py --tx prbs31 --inv 1  # TX pattern (prbs31|prbs7|clock|const), inverted (ITU/Mellanox style)
  sudo tools/nic_prbs.py --rx prbs31          # RX checker polynomial (prbs31|prbs7)
  --lpbk 0xF (serial loopback, self-test), --clear (counters), --watch, --xreset, --ltr/--ltd masks, --capall 0|1, --capture [--out prefix]
On the NIC side: sudo mstlink -d 01:00.0 --test_mode EN --tx_prbs PRBS31 --tx_rate FDR10 --rx_prbs PRBS31 --rx_rate FDR10
Register map: nicprbs_sys.tcl.
"""
import argparse, importlib.util, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("nic_listen", os.path.join(HERE, "nic_listen.py"))
n = importlib.util.module_from_spec(spec); spec.loader.exec_module(n)
R = dict(n.R); R.update({"err": 0xC0, "wrd": 0x100})
PAT = {"prbs31": 0, "prbs7": 1, "clock": 2, "const": 3}

def stable(b, off):
    """counters live in the lane's recovered-clock domain: read until two reads agree"""
    v = b.rd(off)
    for _ in range(8):
        w = b.rd(off)
        if w == v: return w
        v = w
    return v

def status(b):
    st = b.rd(R["lstat"]); ctl = b.rd(R["lctl"])
    print("lane:            3210")
    for name, sh in (("lockedtoref", 0), ("lockedtodata", 4), ("tx_ready", 8), ("rx_ready", 12), ("rx_cal_busy", 16), ("cap_done", 20), ("data_valid", 24)):
        print(f"  {name:13s}  {(st >> sh) & 0xF:04b}")
    pat = {v: k for k, v in PAT.items()}
    print(f"  pll_locked {st >> 28 & 1}  pll_cal_busy {st >> 29 & 1}   tx {pat[(ctl >> 16) & 3]} inv {ctl >> 18 & 1}   rx checker {'prbs7' if ctl >> 24 & 1 else 'prbs31'} inv {ctl >> 25 & 1}   lpbk {(ctl >> 20) & 0xF:04b}   lctl 0x{ctl:08x}")
    for i in range(4):
        f = b.rd(R["freq"] + 16 * i); e = stable(b, R["err"] + 16 * i); w = stable(b, R["wrd"] + 16 * i)
        bits = 64 * w
        if bits:
            ber = e / bits; verdict = "PRBS ok" if ber < 1e-3 else "PRBS ok but polarity inverted (--rxinv)" if ber > 0.999 else "no PRBS / errors"
            if w == 0xFFFFFFFF or e == 0xFFFFFFFF: verdict += " (counter saturated, --clear)"
            txt = f"errors {e:11d} / {bits:13d} bits   BER {ber:.2e}  {verdict}"
        else: txt = "no words"
        print(f"  lane {i}: rx_clkout {f / 1e6:8.3f} MHz   {txt}")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--watch", action="store_true"); ap.add_argument("--capture", action="store_true"); ap.add_argument("--out")
    ap.add_argument("--tx", choices=PAT); ap.add_argument("--inv", type=int, choices=(0, 1)); ap.add_argument("--rx", choices=("prbs31", "prbs7")); ap.add_argument("--rxinv", type=int, choices=(0, 1), help="RX expects inverted sequence (default: follows --inv)")
    ap.add_argument("--lpbk", type=lambda s: int(s, 0), help="serial loopback lane mask"); ap.add_argument("--clear", action="store_true"); ap.add_argument("--xreset", action="store_true")
    ap.add_argument("--ltr", type=lambda s: int(s, 0)); ap.add_argument("--ltd", type=lambda s: int(s, 0)); ap.add_argument("--capall", type=int, choices=(0, 1))
    a = ap.parse_args()
    b = n.t.Bar0(n.find_device()) if hasattr(n, "t") else n.Bar0(n.find_device())
    if b.rd(R["magic"]) != 0xCA7A0001: sys.exit("magic mismatch")
    if b.rd(R["sysid"]) != 0xCA7A0008: sys.exit(f"sysid 0x{b.rd(R['sysid']):08x}: not the nicprbs bitstream")
    n.MODE = "raw"
    ctl = b.rd(R["lctl"])
    if a.ltr is not None: ctl = (ctl & ~(0xF << 4)) | ((a.ltr & 0xF) << 4)
    if a.ltd is not None: ctl = (ctl & ~(0xF << 8)) | ((a.ltd & 0xF) << 8)
    if a.capall is not None: ctl = (ctl & ~(1 << 13)) | (a.capall << 13)
    if a.tx: ctl = (ctl & ~(3 << 16)) | (PAT[a.tx] << 16)
    if a.inv is not None: ctl = (ctl & ~(1 << 18)) | (a.inv << 18)
    rxinv = a.rxinv if a.rxinv is not None else a.inv
    if rxinv is not None: ctl = (ctl & ~(1 << 25)) | (rxinv << 25)
    if a.rx: ctl = (ctl & ~(1 << 24)) | ((a.rx == "prbs7") << 24)
    if a.lpbk is not None: ctl = (ctl & ~(0xF << 20)) | ((a.lpbk & 0xF) << 20)
    if a.clear: ctl ^= 1 << 19
    b.wr(R["lctl"], ctl)
    if a.xreset:
        b.wr(R["lctl"], ctl | 1 << 14); time.sleep(0.1); b.wr(R["lctl"], ctl); time.sleep(0.5); print("transceiver reset pulsed")
    if a.clear: time.sleep(0.5)
    while True:
        status(b)
        if a.capture:
            done, lanes = n.capture(b); st = b.rd(R["lstat"])
            print(f"capture done mask {done:04b}")
            for i in range(4):
                n.analyse(i, lanes[i], 0)
                if a.out:
                    with open(f"{a.out}_lane{i}.bin", "wb") as f:
                        for w in lanes[i]: f.write(w.to_bytes(16, "little"))
        if not a.watch: break
        time.sleep(1); print()

if __name__ == "__main__":
    main()
