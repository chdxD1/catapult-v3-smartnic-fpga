#!/usr/bin/env python3
"""Board telemetry for the Catapult v3 card through the `telemetry` bitstream (BAR0, sysfs mmap, no driver).

  sudo tools/telemetry.py             # one report
  sudo tools/telemetry.py --watch     # every 2 s
  sudo tools/telemetry.py --scan      # I2C bus 2 address scan
  sudo tools/telemetry.py --i2c-read 0x4c 0xfe 2   # raw: device, register, n bytes

Register map: see telemetry_sys.tcl. I2C master = Avalon I2C (Master) Intel FPGA IP at BAR0+0x100.
"""
import argparse, ctypes, glob, mmap, os, struct, sys, time, datetime

VENDOR, DEVICE = 0x1172, 0xCA7A
R = {"leds": 0x00, "magic": 0x10, "uptime": 0x20, "scratch": 0x30, "sysid": 0x40, "timestamp": 0x44,
     "status": 0x50, "temp": 0x60, "pins": 0x70, "bb": 0x80, "i2c": 0x100, "i2c1": 0x200}
BUS = 2                           # --bus 1: retimer + QSFP (core at 0x200, pins bits 4..7, bb bits 2..3)
def i2c_base(): return R["i2c1"] if BUS == 1 else R["i2c"]
def pin_shift(): return 4 if BUS == 1 else 0
def bb_shift(): return 2 if BUS == 1 else 0
CORECLK_HZ = 250_000_000          # I2C master clock = PCIe hard IP coreclkout (Gen3 x4, 128-bit)

# Avalon I2C master CSR (32-bit word offsets)
I2C_TFR_CMD, I2C_RX_DATA, I2C_CTRL, I2C_ISER, I2C_ISR, I2C_STATUS = 0, 1, 2, 3, 4, 5
I2C_TFR_LVL, I2C_RX_LVL, I2C_SCL_LOW, I2C_SCL_HIGH, I2C_SDA_HOLD = 6, 7, 8, 9, 10
STA, STO = 1 << 9, 1 << 8
ISR_NACK, ISR_ARBLOST, ISR_RXOVER = 1 << 2, 1 << 3, 1 << 4


def find_device():
    for d in sorted(glob.glob("/sys/bus/pci/devices/*")):
        try:
            if (int(open(d + "/vendor").read(), 16), int(open(d + "/device").read(), 16)) == (VENDOR, DEVICE):
                return d
        except OSError:
            pass
    sys.exit(f"no PCI device {VENDOR:04x}:{DEVICE:04x}; load the bitstream and warm-reboot")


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


class I2CError(Exception):
    pass


class I2C:
    """Minimal driver: one transfer at a time, polling, 100 kHz."""
    def __init__(self, bar, base, clk_hz=CORECLK_HZ, scl_hz=100_000):
        self.b, self.base = bar, base
        half = clk_hz // scl_hz // 2
        self.reg(I2C_CTRL, 0)                       # disable while configuring
        self.reg(I2C_SCL_LOW, half)
        self.reg(I2C_SCL_HIGH, half)
        self.reg(I2C_SDA_HOLD, max(clk_hz // 1_000_000, 1) * 3)  # ~300 ns
        self.reg(I2C_ISR, ISR_NACK | ISR_ARBLOST | ISR_RXOVER)   # clear sticky bits
        self.reg(I2C_CTRL, 1)                       # EN, standard speed
    def reg(self, idx, val=None):
        if val is None: return self.b.rd(self.base + 4 * idx)
        self.b.wr(self.base + 4 * idx, val)
    def _wait_idle(self, timeout=0.2):
        """STATUS bit0 = bus not idle (also set right after enable until the core has seen a STOP)."""
        t0 = time.time()
        while self.reg(I2C_TFR_LVL) or (self.reg(I2C_STATUS) & 1 and time.time() - t0 < 0.02):
            if time.time() - t0 > timeout: raise I2CError("I2C master stuck busy")
    def _check(self):
        isr = self.reg(I2C_ISR)
        if isr & (ISR_NACK | ISR_ARBLOST | ISR_RXOVER):
            self.reg(I2C_ISR, isr & (ISR_NACK | ISR_ARBLOST | ISR_RXOVER))
            raise I2CError("NACK" if isr & ISR_NACK else "arbitration lost" if isr & ISR_ARBLOST else "rx overflow")
    def xfer(self, addr, wbytes=b"", nread=0):
        """write wbytes (with START), then optional repeated-START read of nread bytes, STOP at the end."""
        while self.reg(I2C_RX_LVL): self.reg(I2C_RX_DATA)   # drain stale rx
        self.reg(I2C_ISR, ISR_NACK | ISR_ARBLOST | ISR_RXOVER)
        if wbytes:
            self.reg(I2C_TFR_CMD, STA | (addr << 1))
            for i, x in enumerate(wbytes):
                last = (i == len(wbytes) - 1) and nread == 0
                self.reg(I2C_TFR_CMD, (STO if last else 0) | x)
        if nread:
            self.reg(I2C_TFR_CMD, STA | (addr << 1) | 1)
            for i in range(nread):
                self.reg(I2C_TFR_CMD, STO if i == nread - 1 else 0)
        self._wait_idle()
        self._check()
        out = bytes(self.reg(I2C_RX_DATA) & 0xFF for _ in range(self.reg(I2C_RX_LVL)))
        if len(out) != nread: raise I2CError(f"expected {nread} bytes, got {len(out)}")
        return out
    def probe(self, addr):
        try:
            self.xfer(addr, nread=1)
            return True
        except I2CError:
            return False
    def read_reg(self, addr, reg, n=1):
        """Register read; the core's RX FIFO is 16 deep, so long reads go in chunks of 8 with auto-increment."""
        out = b""
        while len(out) < n:
            k = min(8, n - len(out))
            out += self.xfer(addr, bytes([reg + len(out)]) if len(out) else bytes([reg]), k) if False else self.xfer(addr, bytes([(reg + len(out)) & 0xFF]), k)
        return out
    def write_reg(self, addr, reg, data): return self.xfer(addr, bytes([reg]) + bytes(data))


class BitBang:
    """Host-driven open-drain I2C through pio_bb/pio_pins (each access is a PCIe round trip, ~5 kHz SCL)."""
    def __init__(self, b): self.b = b; self.set(0, 0)
    def set(self, sda_low, scl_low):
        cur = self.b.rd(R["bb"]) & ~(3 << bb_shift()); self.b.wr(R["bb"], cur | ((scl_low << 1) | sda_low) << bb_shift())
    def sda(self): return (self.b.rd(R["pins"]) >> pin_shift()) & 1
    def scl(self): return (self.b.rd(R["pins"]) >> (pin_shift() + 1)) & 1
    def start(self): self.set(0, 0); self.set(1, 0); self.set(1, 1)
    def stop(self): self.set(1, 1); self.set(1, 0); self.set(0, 0)
    def bit(self, v):
        self.set(0 if v else 1, 1); self.set(0 if v else 1, 0)
        t0 = time.time()
        while not self.scl():                                   # clock stretching
            if time.time() - t0 > 0.05: raise I2CError("SCL stuck low")
        r = self.sda(); self.set(0 if v else 1, 1); return r
    def byte(self, x):
        for i in range(8): self.bit((x >> (7 - i)) & 1)
        return self.bit(1) == 0                                 # ACK
    def recover(self):
        """Bus recovery: up to 9 clocks with SDA released until SDA is high, then STOP."""
        self.set(0, 0)
        for _ in range(9):
            if self.sda(): break
            self.set(0, 1); self.set(0, 0)
        self.stop()
    def read_byte(self, ack):
        v = 0
        for _ in range(8): v = (v << 1) | self.bit(1)
        self.bit(0 if ack else 1)
        return v
    def probe(self, addr):
        """Address probe as a read: ACK -> read one full byte, NACK it, STOP (leaves the slave idle)."""
        try:
            if not self.sda(): self.recover()
            self.start(); ack = self.byte((addr << 1) | 1)
            if ack: self.read_byte(ack=False)
            self.stop(); return ack
        except I2CError:
            self.recover(); return False


def linear11(raw):
    """PMBus LINEAR11: 5-bit signed exponent, 11-bit signed mantissa."""
    exp = (raw >> 11) & 0x1F; man = raw & 0x7FF
    if exp > 15: exp -= 32
    if man > 1023: man -= 2048
    return man * 2.0 ** exp


def tsd_celsius(raw):
    """Arria 10 temperature sensing diode: 10-bit ADC code, T = raw * 693 / 1024 - 265 (Intel TSD formula)."""
    return raw * 693 / 1024 - 265


class BBReg:
    """read_reg/write_reg on top of BitBang, same interface as I2C (used while the core path is debugged)."""
    def __init__(self, b): self.bb = BitBang(b); self.bb.recover()
    def read_reg(self, addr, reg, n=1):
        bb = self.bb
        if not bb.sda(): bb.recover()
        bb.start(); ok = bb.byte(addr << 1) and bb.byte(reg)
        bb.start(); ok = ok and bb.byte((addr << 1) | 1)
        if not ok: bb.stop(); raise I2CError("NACK")
        data = bytes(bb.read_byte(ack=(i < n - 1)) for i in range(n)); bb.stop(); return data
    def write_reg(self, addr, reg, data):
        bb = self.bb; bb.start(); ok = bb.byte(addr << 1) and bb.byte(reg) and all(bb.byte(x) for x in data); bb.stop()
        if not ok: raise I2CError("NACK")


def qsfp_dump(b, i2c, present=None):
    """SFF-8636: lower page 00h (status, monitors) and upper page 00h (identity). present: ModPrsL level if known."""
    prs = present if present is not None else (b.rd(R["pins"]) >> 8) & 1
    print("QSFP ModPrsL =", prs, "(module present)" if prs == 0 else "(NO module detected on the present pin)")
    if not i2c.probe(0x50): print("no answer at 0x50"); return
    def rd(o, n):                                               # modules NACK while busy: retry with pauses
        for attempt in range(8):
            try: return i2c.read_reg(0x50, o, n)
            except I2CError: time.sleep(0.02)
        return i2c.read_reg(0x50, o, n)
    low = b"".join(rd(o, 16) for o in range(0, 128, 16))
    print(f"lower page: {low[:16].hex(' ')} ...")
    for attempt in range(8):
        try: i2c.write_reg(0x50, 127, [0]); break                # select upper page 00h
        except I2CError: time.sleep(0.02)
    time.sleep(0.05)
    up = b"".join(rd(o, 16) for o in range(128, 256, 16))
    ident = {0x0C: "QSFP", 0x0D: "QSFP+", 0x11: "QSFP28", 0x18: "QSFP-DD"}.get(up[0], f"0x{up[0]:02x}")
    txt = lambda a, n: up[a - 128:a - 128 + n].decode("ascii", "replace").strip()
    print(f"identifier   {ident}   revision compliance 0x{low[1]:02x}   status 0x{low[2]:02x} (bit0 data-not-ready, bit1 int_l, bit2 flat mem)")
    print(f"vendor       {txt(148, 16)}  PN {txt(168, 16)}  rev {txt(184, 2)}  SN {txt(196, 16)}  date {txt(212, 8)}")
    print(f"OUI          {up[165-128:168-128].hex(':')}   connector 0x{up[130-128]:02x} (0x0c MPO, 0x23 no separable connector/DAC, 0x07 LC)")
    print(f"nominal rate {up[140-128] * 100 if up[140-128] != 0xFF else up[222-128] * 250} Mb/s per lane   "
          f"ethernet compliance byte 131 = 0x{up[131-128]:02x} (bit0 40G Active, bit1 40GBASE-LR4, bit2 40GBASE-SR4, bit3 40GBASE-CR4, bit4 10GBASE-SR, bit5 LR, bit6 LRM, bit7 extended)   "
          f"extended compliance byte 192 = 0x{up[192-128]:02x} (0x02 100G SR4, 0x03 LR4, 0x06 CWDM4, 0x0b/0x0c 100G CR4 DAC, 0x11 4x10G SR, 0x1x 25G...)")
    print(f"options      {up[193-128:196-128].hex(' ')}   max power class byte 129 = 0x{up[129-128]:02x}   wavelength {int.from_bytes(up[186-128:188-128], 'big') / 20:.1f} nm")
    t = int.from_bytes(low[22:24], "big", signed=True) / 256; vcc = int.from_bytes(low[26:28], "big") / 10000
    print(f"monitors     temp {t:.1f} C   Vcc {vcc:.3f} V   TX fault 0x{low[4]:02x}  LOS 0x{low[3]:02x} (low nibble TX LOS, high RX LOS)")
    for ch in range(4):
        rxp = int.from_bytes(low[34 + 2 * ch:36 + 2 * ch], "big") / 10000; bias = int.from_bytes(low[42 + 2 * ch:44 + 2 * ch], "big") / 500
        txp = int.from_bytes(low[50 + 2 * ch:52 + 2 * ch], "big") / 10000
        print(f"  lane {ch}: RX power {rxp:.4f} mW   TX bias {bias:.2f} mA   TX power {txp:.4f} mW")
    print(f"control      TX disable 0x{low[86]:02x}   RX rate select {low[87]:02x} {low[88]:02x}   power 0x{low[93]:02x} (bit0 power override, bit1 low-power set)")

def retimer(i2c, rate):
    """DS250DF810 at 0x22 (recipe from tow3rs' README): reg 0xFF = 0x03 selects broadcast to all 8 channels,
    reg 0x2F[7:4] = rate (0x0 10.3125, 0x1 10.9375, 0x2 12.5), reg 0x1E[7:5] = 0 bypass CDR / 0xE0 retimed."""
    if not i2c.probe(0x22): print("no answer at 0x22"); return
    if rate:
        i2c.write_reg(0x22, 0xFF, [0x03])
        if rate == "bypass":
            v = i2c.read_reg(0x22, 0x1E)[0]; i2c.write_reg(0x22, 0x1E, [v & 0x1F]); print(f"0x1E: 0x{v:02x} -> 0x{v & 0x1F:02x} (CDR bypass)")
        elif rate == "retimed":
            v = i2c.read_reg(0x22, 0x1E)[0]; i2c.write_reg(0x22, 0x1E, [v | 0xE0]); print(f"0x1E: 0x{v:02x} -> 0x{v | 0xE0:02x} (retimed)")
        else:
            code = {"10.3125": 0x00, "10.9375": 0x10, "12.5": 0x20}[rate]
            v = i2c.read_reg(0x22, 0x2F)[0]; i2c.write_reg(0x22, 0x2F, [(v & 0x0F) | code]); print(f"0x2F: 0x{v:02x} -> 0x{(v & 0x0F) | code:02x} ({rate} Gb/s all channels)")
    for sel, name in ((0x00, "shared/global registers (0xFF=0x00)"), (0x01, "channel 0 (0xFF=0x01)"), (0x03, "broadcast view (0xFF=0x03)")):
        i2c.write_reg(0x22, 0xFF, [sel])
        regs = b"".join(i2c.read_reg(0x22, o, 8) for o in range(0, 0x40, 8))
        print(f"{name}:")
        for o in range(0, 0x40, 16): print(f"  {o:02x}: {regs[o:o + 16].hex(' ')}")

def report(b, i2c):
    t = b.rd(R["temp"])
    print(f"fpga tsd      {tsd_celsius(t & 0x3FF):6.1f} C  (raw 0x{t & 0x3FF:03x}, {t >> 16} conversions)")
    try:
        lo, = i2c.read_reg(0x4C, 0x00); rem, = i2c.read_reg(0x4C, 0x01)
        lof, = i2c.read_reg(0x4C, 0x15); remf, = i2c.read_reg(0x4C, 0x10)
        loc = (lo if lo < 128 else lo - 256) + (lof >> 4) / 16
        remo = (rem if rem < 128 else rem - 256) + (remf >> 4) / 16
        print(f"tmp411 board  {loc:6.2f} C   fpga diode {remo:6.2f} C")
    except I2CError as e:
        print(f"tmp411        error: {e}")
    try:
        vin = linear11(int.from_bytes(i2c.read_reg(0x42, 0x88, 2), "little"))
        iin = linear11(int.from_bytes(i2c.read_reg(0x42, 0x89, 2), "little"))
        pin = linear11(int.from_bytes(i2c.read_reg(0x42, 0x97, 2), "little"))
        tmp = linear11(int.from_bytes(i2c.read_reg(0x42, 0x8D, 2), "little"))
        print(f"lm25066 12V   {vin:6.2f} V  {iin:6.2f} A  {pin:6.1f} W   temp {tmp:5.1f} C  (LINEAR11 raw, coefficients not applied)")
    except I2CError as e:
        print(f"lm25066       error: {e}")
    try:
        vout = int.from_bytes(i2c.read_reg(0x40, 0x8B, 2), "little")
        try:
            mode, = i2c.read_reg(0x40, 0x20)                  # VOUT_MODE: 000xxxxx = linear16, exponent in 5-bit two's complement
        except I2CError:
            mode = 0xFF                                       # command not supported -> show raw
        iout = linear11(int.from_bytes(i2c.read_reg(0x40, 0x8C, 2), "little"))
        tmp = linear11(int.from_bytes(i2c.read_reg(0x40, 0x8D, 2), "little"))
        if mode >> 5 == 0:
            e = mode & 0x1F; e = e - 32 if e > 15 else e
            vtxt = f"{vout * 2.0 ** e:6.3f} V"
        else:
            vtxt = f"raw 0x{vout:04x} (VOUT_MODE 0x{mode:02x})"
        print(f"mp2958 core   {vtxt}  {iout:6.1f} A  temp {tmp:5.1f} C")
    except I2CError as e:
        print(f"mp2958        error: {e}")
    try:
        fru = i2c.xfer(0x51, bytes([0x00, 0x20]), 8) + i2c.xfer(0x51, bytes([0x00, 0x28]), 8)   # 16-bit address 0x0020: serial
        print(f"eeprom serial {fru.decode('ascii', 'replace')}")
    except I2CError as e:
        print(f"mp2958        error: {e}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--watch", action="store_true"); ap.add_argument("--scan", action="store_true")
    ap.add_argument("--i2c-read", nargs=3, type=lambda s: int(s, 0), metavar=("ADDR", "REG", "N"))
    ap.add_argument("--leds", type=lambda s: int(s, 0))
    ap.add_argument("--pins", action="store_true", help="show raw SDA/SCL levels and core drive state")
    ap.add_argument("--scl-khz", type=float, default=100.0, help="I2C core SCL frequency (default 100)")
    ap.add_argument("--bb", action="store_true", help="use host bit-bang instead of the Avalon I2C core")
    ap.add_argument("--bb-read", nargs=3, type=lambda s: int(s, 0), metavar=("ADDR", "REG", "N"), help="register read by bit-banging")
    ap.add_argument("--bb-scan", action="store_true", help="bus scan by host bit-banging (bypasses the I2C core)")
    ap.add_argument("--bus", type=int, choices=(1, 2), default=2, help="I2C bus: 2 = sensors (default), 1 = retimer + QSFP")
    ap.add_argument("--qsfp", action="store_true", help="dump the QSFP module (SFF-8636) on bus 1")
    ap.add_argument("--retimer", action="store_true", help="dump DS250DF810 registers (bus 1, 0x22)")
    ap.add_argument("--retimer-rate", choices=("10.3125", "10.9375", "12.5", "bypass", "retimed"), help="program all 8 retimer channels")
    ap.add_argument("--i2c-write", nargs="+", type=lambda s: int(s, 0), metavar="X", help="ADDR REG BYTE...")
    a = ap.parse_args()
    global BUS
    BUS = a.bus
    if a.qsfp or a.retimer or a.retimer_rate: BUS = 1
    d = find_device(); b = Bar0(d)
    if b.rd(R["magic"]) != 0xCA7A0001: sys.exit("magic mismatch, wrong bitstream?")
    ts = b.rd(R["timestamp"]); st = b.rd(R["status"])
    print(f"{os.path.basename(d)}  build {datetime.datetime.fromtimestamp(ts)}  uptime {datetime.timedelta(seconds=b.rd(R['uptime']))}  "
          f"link Gen{st & 3} x{(st >> 2) & 0xF} ltssm 0x{(st >> 6) & 0x1F:02x}")
    if a.leds is not None: b.wr(R["leds"], a.leds)
    if a.pins:
        for _ in range(5):
            p = b.rd(R["pins"]) >> pin_shift(); print(f"bus {BUS}: sda={p & 1} scl={p >> 1 & 1}  core drives: sda_oe={p >> 2 & 1} scl_oe={p >> 3 & 1}  "
                                                    f"bb=0x{b.rd(R['bb']):x}  QSFP ModPrsL={b.rd(R['pins']) >> 8 & 1} ({'module present' if not b.rd(R['pins']) >> 8 & 1 else 'no module'})")
            time.sleep(0.2)
        return
    if a.bb_scan:
        bb = BitBang(b); bb.recover(); found = [x for x in range(0x08, 0x78) if bb.probe(x)]
        print(f"bit-bang scan, bus {BUS} devices:", " ".join(f"0x{x:02x}" for x in found) or "(none)"); return
    if a.bb_read:
        addr, reg, n = a.bb_read; bb = BitBang(b)
        if not bb.sda(): bb.recover()
        bb.start(); ok = bb.byte(addr << 1); ok &= bb.byte(reg); bb.start(); ok &= bb.byte((addr << 1) | 1)
        data = [bb.read_byte(ack=(i < n - 1)) for i in range(n)]
        bb.stop(); print("ack" if ok else "NACK", bytes(data).hex(" ")); return
    i2c = BBReg(b) if a.bb else I2C(b, i2c_base(), scl_hz=int(a.scl_khz * 1000))
    if a.scan:
        found = [x for x in range(0x08, 0x78) if i2c.probe(x)]
        print(f"i2c bus {BUS} devices:", " ".join(f"0x{x:02x}" for x in found) or "(none)"); return
    if a.i2c_write:
        addr, reg, *data = a.i2c_write; i2c.write_reg(addr, reg, data); print("written"); return
    if a.qsfp: qsfp_dump(b, i2c); return
    if a.retimer or a.retimer_rate: retimer(i2c, a.retimer_rate); return
    if a.i2c_read:
        addr, reg, n = a.i2c_read
        print(i2c.read_reg(addr, reg, n).hex(" ")); return
    while True:
        report(b, i2c)
        if not a.watch: break
        time.sleep(2); print()


if __name__ == "__main__":
    main()
