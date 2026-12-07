#!/usr/bin/env python3
"""AES-256 key schedule and GHASH key powers for the card's ESP engines (pure Python; see fpga/bitw/gen/gen_aes.py for the
reference that is checked against FIPS-197 and the NIST GCM vectors)."""
def _gmul(a, b):
    p = 0
    for _ in range(8):
        if b & 1: p ^= a
        a = (a << 1) ^ (0x11b if a & 0x80 else 0); b >>= 1
    return p & 0xFF
_INV = [0] + [next(b for b in range(1, 256) if _gmul(a, b) == 1) for a in range(1, 256)]
def _affine(x):
    r = 0x63
    for i in range(8):
        bit = (x >> i) & 1
        for s in (0, 1, 2, 3, 4): r ^= (bit << ((i + s) % 8))
    return r & 0xFF
SBOX = [_affine(_INV[a]) for a in range(256)]
_RCON = [0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40]
def key_expand256(key):
    """15 round keys (16 bytes each) of a 32-byte key"""
    w = [list(key[4*i:4*i+4]) for i in range(8)]
    for i in range(8, 60):
        t = list(w[i-1])
        if i % 8 == 0: t = [SBOX[b] for b in t[1:] + t[:1]]; t[0] ^= _RCON[i // 8 - 1]
        elif i % 8 == 4: t = [SBOX[b] for b in t]
        w.append([w[i-8][j] ^ t[j] for j in range(4)])
    return [bytes(sum(w[4*r:4*r+4], [])) for r in range(15)]
def _xtime(a): return ((a << 1) ^ 0x1b) & 0xFF if a & 0x80 else a << 1
def encrypt_block(rks, pt):
    s = [pt[i] ^ rks[0][i] for i in range(16)]
    for r in range(1, 15):
        s = [SBOX[b] for b in s]
        s = [s[(i + 4 * (i % 4)) % 16] for i in range(16)]
        if r != 14:
            o = []
            for c in range(4):
                a = s[4*c:4*c+4]
                o += [_xtime(a[0]) ^ (_xtime(a[1]) ^ a[1]) ^ a[2] ^ a[3], a[0] ^ _xtime(a[1]) ^ (_xtime(a[2]) ^ a[2]) ^ a[3],
                      a[0] ^ a[1] ^ _xtime(a[2]) ^ (_xtime(a[3]) ^ a[3]), (_xtime(a[0]) ^ a[0]) ^ a[1] ^ a[2] ^ _xtime(a[3])]
            s = o
        s = [s[i] ^ rks[r][i] for i in range(16)]
    return bytes(s)
def gf128_mul(x, y):
    R = 0xE1 << 120; z = 0; v = x
    for i in range(128):
        if (y >> (127 - i)) & 1: z ^= v
        v = (v >> 1) ^ (R if v & 1 else 0)
    return z
def sa_material(key):
    """round keys (list of 15 bytes objects) and H^1..H^4 (ints, GCM bit order) for a 32-byte AES-256 key"""
    rks = key_expand256(key); h = int.from_bytes(encrypt_block(rks, bytes(16)), "big")
    hp = [h, gf128_mul(h, h)]; hp.append(gf128_mul(hp[1], h)); hp.append(gf128_mul(hp[2], h))
    return rks, hp
assert encrypt_block(key_expand256(bytes(range(32))), bytes.fromhex("00112233445566778899aabbccddeeff")).hex() == "8ea2b7ca516745bfeafc49904b496089"
