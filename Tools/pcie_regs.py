#!/usr/bin/env python3
"""Talk to the pcie_leds / telemetry bitstream on the Catapult v3 card through BAR0 (sysfs mmap, no driver).

  sudo tools/pcie_regs.py                 # dump registers
  sudo tools/pcie_regs.py --leds 0x81     # set LED[7:0]
  sudo tools/pcie_regs.py --scratch 0xdeadbeef
  sudo tools/pcie_regs.py --watch         # dump once per second
"""
import argparse, ctypes, glob, mmap, os, struct, sys, time, datetime

VENDOR, DEVICE = 0x1172, 0xCA7A
REGS = {  # BAR0 byte offsets, see pcie_leds_sys.tcl
    "leds": 0x00, "magic": 0x10, "uptime": 0x20, "scratch": 0x30, "sysid": 0x40, "timestamp": 0x44, "status": 0x50,
}
LTSSM = {  # Intel Arria 10 hard IP ltssmstate encoding
    0x00: "Detect.Quiet", 0x01: "Detect.Active", 0x02: "Polling.Active", 0x03: "Polling.Compliance",
    0x04: "Polling.Configuration", 0x05: "Polling.Speed", 0x06: "Config.LinkwidthStart", 0x07: "Config.LinkAccept",
    0x08: "Config.LanenumAccept", 0x09: "Config.LanenumWait", 0x0A: "Config.Complete", 0x0B: "Config.Idle",
    0x0C: "Recovery.RcvLock", 0x0D: "Recovery.RcvConfig", 0x0E: "Recovery.Idle", 0x0F: "L0", 0x10: "Disable",
    0x11: "Loopback.Entry", 0x12: "Loopback.Active", 0x13: "Loopback.Exit", 0x14: "HotReset", 0x15: "L0s",
    0x19: "L2.TransmitWake", 0x1A: "Speed.Recovery", 0x1B: "Recovery.Eq.Phase0", 0x1C: "Recovery.Eq.Phase1",
    0x1D: "Recovery.Eq.Phase2", 0x1E: "Recovery.Eq.Phase3"}

def find_device():
    for d in sorted(glob.glob("/sys/bus/pci/devices/*")):
        try:
            v = int(open(d + "/vendor").read(), 16); dev = int(open(d + "/device").read(), 16)
        except OSError:
            continue
        if (v, dev) == (VENDOR, DEVICE):
            return d
    sys.exit(f"no PCI device {VENDOR:04x}:{DEVICE:04x} found (is the bitstream loaded and the bus rescanned?)")

class Bar0:
    """32-bit register access: mmap of sysfs resource0 accessed through a ctypes uint32 array, so every
    read/write is one 32-bit MMIO access. (struct.pack_into / slice access on the mmap splits a 32-bit
    store into several narrower ones, which replays FIFO pushes and register side effects; pread/pwrite
    on memory BARs is not supported by the kernel.)"""
    def __init__(self, d):
        start, end = (int(x, 16) for x in open(d + "/resource").readline().split()[:2])
        self.size = end - start + 1
        try:
            with open(d + "/enable", "w") as f: f.write("1")   # memory space enable after a rescan
        except OSError:
            pass
        self.fd = os.open(d + "/resource0", os.O_RDWR | os.O_SYNC)
        self.m = mmap.mmap(self.fd, self.size, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
        self.words = (ctypes.c_uint32 * (self.size // 4)).from_buffer(self.m)
    def rd(self, off): return self.words[off >> 2]
    def wr(self, off, val): self.words[off >> 2] = val & 0xFFFFFFFF
def dump(b):
    magic = b.rd(REGS["magic"]); up = b.rd(REGS["uptime"]); ts = b.rd(REGS["timestamp"])
    print(f"magic     0x{magic:08x}  {'OK' if magic == 0xCA7A0001 else 'UNEXPECTED'}")
    print(f"sysid     0x{b.rd(REGS['sysid']):08x}  build {datetime.datetime.fromtimestamp(ts)} (0x{ts:08x})")
    print(f"uptime    {up} s ({datetime.timedelta(seconds=up)})")
    print(f"leds      0x{b.rd(REGS['leds']):03x}")
    print(f"scratch   0x{b.rd(REGS['scratch']):08x}")
    st = b.rd(REGS["status"])
    if st != 0xFFFFFFFF:
        speed = st & 3; lanes = (st >> 2) & 0xF; ltssm = (st >> 6) & 0x1F
        print(f"link      Gen{speed} x{lanes}  ltssm {ltssm} {LTSSM.get(ltssm, '?')}  dlup={st >> 11 & 1} "
              f"derr_rpl={st >> 12 & 1} derr_cor_ext_rpl={st >> 13 & 1} derr_cor_ext_rcv={st >> 14 & 1}")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--leds", type=lambda s: int(s, 0)); ap.add_argument("--scratch", type=lambda s: int(s, 0))
    ap.add_argument("--watch", action="store_true"); ap.add_argument("--raw", type=lambda s: int(s, 0), help="hexdump N bytes")
    a = ap.parse_args()
    d = find_device(); b = Bar0(d)
    print(f"device {os.path.basename(d)}  BAR0 {open(d + '/resource').readline().split()[0]} size {b.size}")
    if a.leds is not None: b.wr(REGS["leds"], a.leds)
    if a.scratch is not None: b.wr(REGS["scratch"], a.scratch)
    if a.raw:
        for off in range(0, a.raw, 16):
            print(f"{off:04x}: " + " ".join(f"{b.rd(off + i):08x}" for i in range(0, 16, 4)))
    while True:
        dump(b)
        if not a.watch: break
        time.sleep(1); print()

if __name__ == "__main__":
    main()
