#!/usr/bin/env python3
"""Dump the card's M24128 FRU EEPROM (I2C bus 2, 0x51, 16-bit addresses) through the bit-bang path."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import telemetry as T

def main():
    n = int(sys.argv[1], 0) if len(sys.argv) > 1 else 256
    b = T.Bar0(T.find_device()); bb = T.BitBang(b); bb.recover()
    data = b""
    for off in range(0, n, 32):
        bb.start(); ok = bb.byte(0x51 << 1) and bb.byte(off >> 8) and bb.byte(off & 0xFF)
        bb.start(); ok = ok and bb.byte((0x51 << 1) | 1)
        if not ok: bb.stop(); data += b"?" * 32; continue
        data += bytes(bb.read_byte(ack=(i < 31)) for i in range(32)); bb.stop()
    for i in range(0, len(data), 16):
        c = data[i:i + 16]
        print("%04x: %-48s %s" % (i, c.hex(" "), "".join(chr(x) if 32 <= x < 127 else "." for x in c)))

if __name__ == "__main__":
    main()
