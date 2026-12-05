#!/usr/bin/env python3
"""Host side of the `bitw` bitstream (bump-in-the-wire: NIC lanes <-> QSFP lanes).

  sudo tools/bitw.py                         # both sides: locks, alignment, lane map, counters, relay statistics
  sudo tools/bitw.py --watch
  sudo tools/bitw.py --side n --clear        # per-side knobs: --clear --xreset --lpbk MASK --no-am 0|1 --rxinv MASK --txinv MASK
  sudo tools/bitw.py --side q --capture      # marker-triggered capture + software PCS decode of that side's RX
  sudo tools/bitw.py --side n --set 100 drop  # VLAN table: --set VID pass|drop|swap|push|pop [NEWVID [PCP]], --dump, --table-clear
After a power cycle the QSFP retimer is back at 25G: sudo tools/bitw.py --retimer-rate 10.3125 (never read the DAC EEPROM at 0x50).
Register map: bitw_sys.tcl. Side n = ConnectX-4 Lx lanes (12.89 Gb/s), side q = QSFP lanes (10.3125 Gb/s).
"""
import argparse, importlib.util, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("qsfp40am", os.path.join(HERE, "qsfp40am.py"))
q = importlib.util.module_from_spec(spec); spec.loader.exec_module(q)
t = q.t
SIDE = {"n": 0x400, "q": 0x700}
CAP = {"n": 0x10000, "q": 0x20000}
RATE = {"n": 201.416, "q": 161.133}
REG = {"lctl": 0x00, "lstat": 0x10, "freq": 0x20, "am": 0x60, "bad": 0xA0, "blk": 0xE0, "align": 0x120, "amg": 0x130,
       "rxf": 0x140, "rxcrc": 0x150, "rxctrl": 0x160, "rxshort": 0x170, "fin": 0x180, "fdrop": 0x190, "flvl": 0x1A0, "fout": 0x1B0,
       "txf": 0x1C0, "txpz": 0x1D0, "txg": 0x1E0, "vpass": 0x1F0, "vdrop": 0x200, "vswap": 0x210, "vpush": 0x220, "vpop": 0x230, "txdbg": 0x240, "ffdbg": 0x250, "punt": 0x260, "inject": 0x270, "flood": 0x280}
GLB = {"gwmaclo": 0xC0, "gwmachi": 0xD0, "ctl": 0xE0, "hin": 0xF0, "hdrop": 0x100, "hlvl": 0x110, "hout": 0x120}
TBL = {"n": 0x30000, "q": 0x34000}
ACT = {"pass": 0, "drop": 1, "swap": 2, "push": 3, "pop": 4}

def status(b, s):
    base = SIDE[s]; rd = lambda r, i=0: b.rd(base + REG[r] + 16 * i)
    st = rd("lstat"); ctl = rd("lctl"); al = rd("align")
    if s == "n":
        c = b.rd(GLB["ctl"]); m = (b.rd(GLB["gwmachi"]) << 32) | b.rd(GLB["gwmaclo"])
        print(f"gateway MAC {':'.join(f'{(m >> (8*k)) & 255:02x}' for k in range(5, -1, -1))}  control VLAN {c & 0xFFF} pcp {(c >> 12) & 7}  punt/inject {'ON' if c >> 16 & 1 else 'off'}")
    print(f"side {s} ({'NIC lanes 12.89' if s == 'n' else 'QSFP lanes 10.3125'} Gb/s)   lane 3210")
    for name, sh in (("lockedtoref", 0), ("lockedtodata", 4), ("blk_lock", 8), ("rx_ready", 12), ("cap_done", 20), ("tx_ready", 24)):
        print(f"  {name:13s}  {(st >> sh) & 0xF:04b}")
    lm = al >> 24
    print(f"  pll_locked {st >> 28 & 1}  cal_busy {st >> 29 & 1}  ALIGNED {st >> 30 & 1}  lane map phys->logical {[(lm >> (2*k)) & 3 for k in range(4)]}  "
          f"align losses {al & 0xFFFFFF}  marker groups {rd('amg')}" + (f"  ModPrsL {st >> 31 & 1}" if s == "q" else ""))
    print(f"  lctl 0x{ctl:08x}: txinv {ctl & 0xF:04b} rxinv {(ctl >> 28) & 0xF:04b} lpbk {(ctl >> 18) & 0xF:04b} no_am {ctl >> 16 & 1}")
    for i in range(4):
        am = rd("am", i); lid = am >> 28
        print(f"  lane {i}: rx_clkout {rd('freq', i) / 1e6:8.3f} MHz (want {RATE[s]})  markers {am & 0xFFFFFFF:9d} (last id {lid if lid < 4 else '-'})"
              f"  bad headers {rd('bad', i):10d}  blocks {rd('blk', i):12d}")
    print(f"  rx_mac: frames {rd('rxf')}  crc errors {rd('rxcrc')}  pause/ctrl dropped {rd('rxctrl')}  runts {rd('rxshort')}   pause gen {'on' if ctl >> 23 & 1 else 'off'}")
    print(f"  fifo (fed by this RX): in {rd('fin')}  drops {rd('fdrop')}  level {rd('flvl')} words  out {rd('fout')}   |   this TX: frames {rd('txf')}  pause frames {rd('txpz')}  groups {rd('txg')}")
    print(f"  vlan table {'BYPASSED' if ctl >> 25 & 1 else 'active'}: pass {rd('vpass')}  drop {rd('vdrop')}  swap {rd('vswap')}  push {rd('vpush')}  pop {rd('vpop')}")
    print(f"  classify: punted {rd('punt')}  injected {rd('inject')}  flooded {rd('flood')}" + (f"   hairpin fifo: in {b.rd(GLB['hin'])} drops {b.rd(GLB['hdrop'])} level {b.rd(GLB['hlvl'])} out {b.rd(GLB['hout'])}" if s == "n" else ""))
    td = rd('txdbg'); fdb = rd('ffdbg')
    print(f"  tx_mac: st {td & 3} holding {td >> 2 & 1} blocked {td >> 3 & 1} pz_pend {td >> 4 & 1} pz_act {td >> 5 & 1} inframe {td >> 6 & 1} gv {td >> 7 & 1} hold_q {td >> 16}   "
          f"fifo: used {fdb >> 19} full {fdb >> 15 & 1} tokfull {fdb >> 14 & 1} empty {fdb >> 13 & 1} tokempty {fdb >> 12 & 1} credit {fdb & 0xFF}")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", choices=("n", "q")); ap.add_argument("--watch", action="store_true"); ap.add_argument("--capture", action="store_true")
    ap.add_argument("--clear", action="store_true"); ap.add_argument("--xreset", action="store_true")
    ap.add_argument("--lpbk", type=lambda s: int(s, 0)); ap.add_argument("--rxinv", type=lambda s: int(s, 0)); ap.add_argument("--txinv", type=lambda s: int(s, 0))
    ap.add_argument("--no-am", type=int, choices=(0, 1), dest="no_am"); ap.add_argument("--pause", type=int, choices=(0, 1), help="PAUSE generation on/off"); ap.add_argument("--vlan-bypass", type=int, choices=(0, 1), dest="vbypass");
    ap.add_argument("--set", nargs="+", metavar="X", help="VLAN table entry for --side: VID ACTION [NEWVID [PCP]] (VID 0 = untagged; action pass|drop|swap|push|pop)")
    ap.add_argument("--dump", action="store_true", help="list non-zero VLAN table entries of --side")
    ap.add_argument("--gw-mac", dest="gwmac", help="gateway MAC (frames to it are punted), e.g. 02:ca:7a:00:00:10")
    ap.add_argument("--ctl", nargs="+", metavar="X", help="control VLAN: VID [PCP]")
    ap.add_argument("--punt", type=int, choices=(0, 1), help="punt/inject enable")
    ap.add_argument("--table-clear", action="store_true", dest="tclear", help="zero the VLAN table of --side");
    ap.add_argument("--retimer-rate", choices=("10.3125", "10.9375", "12.5", "bypass", "retimed"), help="program the DS250DF810 on bus 1 (volatile: redo after every power cycle)"); ap.add_argument("--retimer", action="store_true", help="dump retimer registers"); ap.add_argument("--ltr", type=lambda s: int(s, 0)); ap.add_argument("--ltd", type=lambda s: int(s, 0))
    a = ap.parse_args()
    b = t.Bar0(t.find_device())
    if b.rd(0x10) != 0xCA7A0001: sys.exit("magic mismatch")
    if b.rd(0x40) != 0xCA7A000D: sys.exit(f"sysid 0x{b.rd(0x40):08x}: not the bitw (punt) bitstream")
    if a.retimer or a.retimer_rate:
        t.BUS = 1; i2c = t.I2C(b, 0x200, clk_hz=100_000_000); t.retimer(i2c, a.retimer_rate); return
    if a.gwmac:
        m = int(a.gwmac.replace(":", ""), 16); b.wr(GLB["gwmaclo"], m & 0xFFFFFFFF); b.wr(GLB["gwmachi"], m >> 32); print(f"gateway MAC {a.gwmac}")
    if a.ctl or a.punt is not None:
        c = b.rd(GLB["ctl"])
        if a.ctl: c = (c & ~0x7FFF) | (int(a.ctl[0], 0) & 0xFFF) | ((int(a.ctl[1], 0) & 7) << 12 if len(a.ctl) > 1 else 0)
        if a.punt is not None: c = (c & ~(1 << 16)) | (a.punt << 16)
        b.wr(GLB["ctl"], c); print(f"control VLAN {c & 0xFFF} pcp {(c >> 12) & 7} punt {'on' if c >> 16 & 1 else 'off'}")
    sides = [a.side] if a.side else ["n", "q"]
    for s in sides:
        base = SIDE[s]; ctl = b.rd(base + REG["lctl"])
        if a.ltr is not None: ctl = (ctl & ~(0xF << 4)) | ((a.ltr & 0xF) << 4)
        if a.ltd is not None: ctl = (ctl & ~(0xF << 8)) | ((a.ltd & 0xF) << 8)
        if a.lpbk is not None: ctl = (ctl & ~(0xF << 18)) | ((a.lpbk & 0xF) << 18)
        if a.rxinv is not None: ctl = (ctl & ~(0xF << 28)) | ((a.rxinv & 0xF) << 28)
        if a.txinv is not None: ctl = (ctl & ~0xF) | (a.txinv & 0xF)
        if a.no_am is not None: ctl = (ctl & ~(1 << 16)) | (a.no_am << 16)
        if a.pause is not None: ctl = (ctl & ~(1 << 23)) | (a.pause << 23)
        if a.vbypass is not None: ctl = (ctl & ~(1 << 25)) | (a.vbypass << 25)
        if a.clear: ctl ^= 1 << 17
        b.wr(base + REG["lctl"], ctl)
        if a.xreset:
            b.wr(base + REG["lctl"], ctl | 1 << 14); time.sleep(0.1); b.wr(base + REG["lctl"], ctl); time.sleep(0.5); print(f"side {s}: transceiver reset pulsed")
    if a.clear: time.sleep(0.3)
    if a.set or a.dump or a.tclear:
        if not a.side: sys.exit("--side n|q required for table operations")
        base = TBL[a.side]
        if a.tclear:
            for i in range(4096): b.wr(base + 4 * i, 0)
            print(f"side {a.side}: table cleared")
        if a.set:
            vid = int(a.set[0], 0); act = ACT[a.set[1]]; nv = int(a.set[2], 0) if len(a.set) > 2 else 0; pcp = int(a.set[3], 0) if len(a.set) > 3 else 0
            b.wr(base + 4 * vid, act | (nv << 4) | (pcp << 16)); print(f"side {a.side}: vid {vid} -> {a.set[1]}" + (f" {nv} pcp {pcp}" if act in (2, 3) else ""))
        if a.dump:
            names = {v: k for k, v in ACT.items()}
            for i in range(4096):
                e = b.rd(base + 4 * i)
                if e: print(f"  vid {i:4d}: {names.get(e & 15, e & 15):5s} vid {(e >> 4) & 0xFFF} pcp {(e >> 16) & 7}")
        return
    while True:
        for s in sides:
            status(b, s)
            if a.capture:
                q.R["cap"] = CAP[s]; q.R["lctl"] = SIDE[s] + REG["lctl"]; q.R["lstat"] = SIDE[s] + REG["lstat"]
                done, lanes = q.capture(b, trigger=True); print(f"  capture done mask {done:04b}")
                if done == 0xF: q.analyse(lanes, (b.rd(q.R["lctl"]) >> 26) & 1)
            print()
        if not a.watch: break
        time.sleep(1)

if __name__ == "__main__":
    main()
