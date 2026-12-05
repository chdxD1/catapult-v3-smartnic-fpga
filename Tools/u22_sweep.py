#!/usr/bin/env python3
"""Sweep the U22 transceiver controls (oe, dir[2:0], io[3] drive) and scan I2C bus 2 in each state.
Looks for the bus segment with LM25066 0x42 / PCA9535 0x27 / NIC 0x48 that the factory shell may gate."""
import sys, os, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import telemetry as T

U22O, U22I = 0x90, 0xA0

def main():
    b = T.Bar0(T.find_device()); i2c = T.I2C(b, T.R["i2c"])
    def scan(): return " ".join("%02x" % x for x in range(0x08, 0x78) if i2c.probe(x))
    def state():
        v = b.rd(U22I); return "io=%s j11=%s" % (format(v & 0xF, "04b"), format((v >> 4) & 7, "03b"))
    print("default (oe=1):", state(), "| bus:", scan())
    for d in range(8):
        for drive3 in (None, 0, 1):
            val = 0 | (d << 1)
            if drive3 is not None: val |= (drive3 << 7) | (1 << 11)
            b.wr(U22O, val); time.sleep(0.05)
            print("oe=0 dir=%s io3=%s: %s | bus: %s" % (format(d, "03b"), "z" if drive3 is None else drive3, state(), scan()))
    b.wr(U22O, 1); print("restored:", state())

if __name__ == "__main__":
    main()
