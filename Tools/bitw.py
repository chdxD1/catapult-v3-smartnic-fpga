#!/usr/bin/env python3
"""Host side of the `bitw` bitstream (VXLAN EVPN leaf data plane: NIC lanes <-> QSFP lanes).

  sudo tools/bitw.py                          # both sides: locks, alignment, counters (rx_mac, fwd, FIFOs, editor, tx_mac)
  sudo tools/bitw.py --side n --clear         # per-side knobs: --clear --xreset --lpbk MASK --no-am 0|1 --rxinv MASK --txinv MASK --pause 0|1
  sudo tools/bitw.py --fwd 1 --punt 1 --gw-mac 02:ca:7a:00:00:10 --my-ip 192.168.90.1 --ctl 4000 0
  sudo tools/bitw.py --resp 1 --punt-limit 50000   # ARP/ND responder for the anycast gateway on, punts limited to 50k frames/s per side
  sudo tools/bitw.py --tables-clear           # zero every table (both sides' copies) and the local state file
  sudo tools/bitw.py --vtep 0 192.168.90.2 7c:fe:90:b4:b5:80
  sudo tools/bitw.py --vlan 100 l3=1 vrf=1 l2vni=10100 svi=192.168.81.1
  sudo tools/bitw.py --flood 100 192.168.90.2,192.168.90.3   # BUM flood list of VLAN 100 (VTEP IPs; MACs from the VTEP entries) | --flood-del 100
  sudo tools/bitw.py --vni 10100 l2 100   |   --vni 20001 l3 1
  sudo tools/bitw.py --mac 100 00:00:00:00:00:a1 remote 0   |   --mac 100 02:00:00:00:01:10 local 100
  sudo tools/bitw.py --nh 1 local 200 02:00:00:00:02:20   |   --nh 2 remote 0 20001 00:11:22:33:44:dd   |   --nh 0 punt   |   --nh 4 self
  sudo tools/bitw.py --route 1 192.168.82.20/32 1   |   --default 1 0   |   --route 1 2001:db8:82::/64 1 (IPv6: lengths 32..64 step 4, 80, 96, 112, 120, 124, 127, 128; others are expanded)
  sudo tools/bitw.py --load topo.json         # everything above from one file (see evpn_test.sh)
  sudo tools/bitw.py --activity              # read + clear the activity bitmaps: local MACs / neighbour /32s seen as source on the NIC side
  sudo tools/bitw.py --learn                  # pop the learn FIFO: {vid, mac} of unknown (or moved) source MACs seen on the NIC side
  tools/evpnd.py keeps the tables equal to the kernel state of the gateway namespace (FRR EVPN control plane).
After a power cycle the QSFP retimer is back at 25G: sudo tools/bitw.py --retimer-rate 10.3125 (never read the DAC EEPROM at 0x50).
Register map and table layouts: bitw_sys.tcl, fwd.v. Hashes are zlib crc32 of the little-endian key (two ways: crc[10:0] / crc[26:16]).
"""
import argparse, importlib.util, ipaddress, json, os, sys, time, zlib
HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("qsfp40am", os.path.join(HERE, "qsfp40am.py"))
q = importlib.util.module_from_spec(spec); spec.loader.exec_module(q)
t = q.t
SYSID = int(os.environ.get("BITW_SYSID", "0xCA7A0014"), 0)        # BITW_SYSID=0xCA7A000E to drive an older bitstream (tables may differ)
SIDE = {"n": 0x400, "q": 0x800}
CAP = {"n": 0x10000, "q": 0x20000}
RATE = {"n": 201.416, "q": 161.133}
REG = {"lctl": 0x00, "lstat": 0x10, "freq": 0x20, "am": 0x60, "bad": 0xA0, "blk": 0xE0, "align": 0x120, "amg": 0x130,
       "rxf": 0x140, "rxcrc": 0x150, "rxctrl": 0x160, "rxshort": 0x170, "fin": 0x180, "fdrop": 0x190, "flvl": 0x1A0, "fout": 0x1B0,
       "txf": 0x1C0, "txpz": 0x1D0, "txg": 0x1E0, "fl2": 0x1F0, "fdrp": 0x200, "fl3": 0x210, "fdcp": 0x220, "fmiss": 0x230, "txdbg": 0x240, "ffdbg": 0x250,
       "punt": 0x260, "inject": 0x270, "flood": 0x280, "ef": 0x290, "edrop": 0x2A0, "eenc": 0x2B0, "edec": 0x2C0, "fdbg": 0x2D0, "rcop": 0x2E0, "rdrop": 0x2F0, "resp": 0x300, "rlim": 0x310, "mir": 0x320, "min": 0x330, "mdrop": 0x340, "etx": 0x350, "erx": 0x360, "ebad": 0x370, "eovf": 0x380}
GLB = {"plimn": 0x60, "plimq": 0x70, "gwmaclo": 0xC0, "gwmachi": 0xD0, "ctl": 0xE0, "hin": 0xF0, "hdrop": 0x100, "hlvl": 0x110, "hout": 0x120,
       "myip": 0x130, "twaddr": 0x140, "twd0": 0x150, "twd1": 0x160, "twd2": 0x170, "twd3": 0x190, "twgo": 0x1A0,
       "actaddr": 0x1B0, "actctl": 0x1C0, "actq": 0x1D0, "learnhi": 0x1E0, "learnlo": 0x1F0}
TBL = {"vlan": 0, "mac0": 1, "mac1": 2, "vni0": 3, "vni1": 4, "vtep": 5, "route": 6, "default": 7, "nh": 8, "rt6lo": 9, "rt6hi": 10, "default6": 11, "flood": 12, "acl": 13, "sess": 14, "sa": 15}
FLOOD_SLOTS = 4096
L6 = [32, 36, 40, 44, 48, 52, 56, 60, 64, 80, 96, 112, 120, 124, 127, 128]      # IPv6 prefix lengths with a hash table (fwd.v L6)
STATE = "/var/tmp/bitw_tables.json"
NH_TYPES = {"punt": 0, "local": 1, "remote": 2, "drop": 3, "self": 4}      # self: a local address of an SVI (punted; the card answers ND for it)

def plim_regs(pps):
    """punt rate limit registers per side for pps frames/s: {burst[31:16], tokens per 65536 RX clocks[15:0]}; 0 = off"""
    out = {}
    for s, reg in (("n", "plimn"), ("q", "plimq")):
        rate = round(pps * 65536 / (RATE[s] * 1e6)) if pps else 0
        out[reg] = 0 if not pps else (max(8, 4 * rate) << 16) | max(1, rate)
    return out
def plim_pps(v, s): return (v & 0xFFFF) * RATE[s] * 1e6 / 65536

def mac2int(m): return int(m.replace(":", ""), 16)
def int2mac(v): return ":".join(f"{(v >> (8 * k)) & 255:02x}" for k in range(5, -1, -1))
def ip2int(a): return int(ipaddress.IPv4Address(a))
def crc(key, nbytes): return zlib.crc32(key.to_bytes(nbytes, "little"))
def key6(ln, vrf, pfx):
    """fwd.v key6: the 128-bit prefix folded to 48 bits, {len, vrf, fold}"""
    f = (pfx >> 64) ^ (pfx & (1 << 64) - 1); fold = (f & (1 << 48) - 1) ^ ((f >> 48) << 32)
    return ln << 56 | (vrf & 255) << 48 | fold

class Tables:
    """Programs the lookup tables (the FPGA has no read-back; a JSON state file remembers what is where)."""
    def __init__(self, b):
        self.b = b
        try: self.st = json.load(open(STATE))
        except Exception: self.st = {}
        for k in ("vlan", "mac", "vni", "vtep", "route", "default", "nh", "route6", "default6", "flood", "acl", "sess", "sa"): self.st.setdefault(k, {})
    def save(self): json.dump(self.st, open(STATE, "w"), indent=1)
    def write(self, table, index, data):
        b = self.b
        b.wr(GLB["twd0"], data & 0xFFFFFFFF); b.wr(GLB["twd1"], (data >> 32) & 0xFFFFFFFF); b.wr(GLB["twd2"], (data >> 64) & 0xFFFFFFFF); b.wr(GLB["twd3"], (data >> 96) & 0xFFFFFFFF)
        b.wr(GLB["twaddr"], (table << 28) | (index & 0xFFFF))
        b.wr(GLB["twgo"], b.rd(GLB["twgo"]) ^ 1)
    def clear(self):
        for tb, n in ((0, 4096), (1, 2048), (2, 2048), (3, 512), (4, 512), (5, 256), (6, 25 * 512), (7, 256), (8, 4096), (9, 1), (10, 16 * 512), (11, 256), (12, FLOOD_SLOTS)):
            for i in range(n): self.write(tb, i, 0)
        self.st = {k: {} for k in ("vlan", "mac", "vni", "vtep", "route", "default", "nh", "route6", "default6", "flood", "acl", "sess", "sa")}; self.save()
    # ---- mirroring: ACL (table 13, 16 rules) and sessions (table 14, 16 entries; layouts in fwd.v / edit.v) ----
    @staticmethod
    def _vm(pfx):
        """'ip/len' (v4 or v6) -> (value, mask) as 128-bit numbers; None -> match anything"""
        if not pfx: return 0, 0
        n = ipaddress.ip_network(pfx, strict=False)
        return int(n.network_address), int(n.netmask)
    ACTIONS = {"mirror": 0, "encrypt": 1}
    def acl(self, rule, side="any", ver=0, src=None, dst=None, proto=None, sport=None, dport=None, vni=None, action="mirror", idx=0, delete=False):
        """rule: match fields (None = any) -> action mirror (idx = session) or encrypt (idx = SA)"""
        base = (int(rule) & 31) << 3
        if delete:
            self.write(TBL["acl"], base | 5, 0); self.st["acl"].pop(str(rule), None); self.save(); return
        sv, sm = self._vm(src); dv, dm = self._vm(dst)
        w4 = ((proto & 255) << 120 | 0xFF << 112 if proto is not None else 0) | ((sport & 0xFFFF) << 96 | 0xFFFF << 80 if sport is not None else 0) \
           | ((dport & 0xFFFF) << 64 | 0xFFFF << 48 if dport is not None else 0) | ((vni & 0xFFFFFF) << 24 | 0xFFFFFF if vni is not None else 0)
        fl = 1 | (2 if side in ("nic", "any") else 0) | (4 if side in ("fabric", "any") else 0) | ((int(ver) & 3) << 4) | ((int(idx) & 255) << 16) | (self.ACTIONS[action] << 24)
        for w, d in ((0, sv), (1, sm), (2, dv), (3, dm), (4, w4), (5, fl)): self.write(TBL["acl"], base | w, d)
        self.st["acl"][str(rule)] = dict(side=side, ver=ver, src=src, dst=dst, proto=proto, sport=sport, dport=dport, vni=vni, action=action, idx=idx); self.save()
    def sa(self, idx, key=None, salt=None, spi=None, seq=0, delete=False):
        """ESP SA idx (0..255): AES-256 key (64 hex chars), salt (32-bit), SPI (the decryption side finds the SA by spi & 255, so spi & 255 == idx)"""
        import aesgcm
        base = (int(idx) & 255) << 5
        if delete:
            self.write(TBL["sa"], base | 21, 0); self.write(TBL["sa"], base | 16, 0); self.st["sa"].pop(str(idx), None); self.save(); return
        k = bytes.fromhex(key); rks, hp = aesgcm.sa_material(k)
        for i, rk in enumerate(rks): self.write(TBL["sa"], base | i, int.from_bytes(rk, "little"))
        self.write(TBL["sa"], base | 16, (int(salt) & 0xFFFFFFFF) << 96 | (int(spi) & 0xFFFFFFFF) << 64 | (int(seq) & (1 << 64) - 1))
        for i, h in enumerate(hp): self.write(TBL["sa"], base | (17 + i if i < 4 else 18 + i), h)      # H^1..H^4 in words 17..20, H^5..H^8 in 22..25 (21 = salt/SPI/valid)
        self.write(TBL["sa"], base | 21, (int(salt) & 0xFFFFFFFF) << 96 | (int(spi) & 0xFFFFFFFF) << 64 | 1 << 63)
        self.st["sa"][str(idx)] = dict(key=key, salt=int(salt), spi=int(spi), seq=int(seq)); self.save()
    def session(self, idx, vtep_ip="0.0.0.0", vtep_mac="00:00:00:00:00:00", vni=0, rmac="00:00:00:00:00:00", gre_sip="0.0.0.0", gre_dip="0.0.0.0", sa=None, delete=False):
        """mirror session: VXLAN to vtep (mirror L3VNI vni, inner dst = the target leaf's rmac), then GRE from gre_sip to gre_dip (both IPv4
        or both IPv6); with sa the GRE is ESP-protected (transport mode, next header 47) with that SA, the collector decrypts"""
        base = (int(idx) & 15) << 2
        if delete:
            for w in range(4): self.write(TBL["sess"], base | w, 0)
            self.st["sess"].pop(str(idx), None); self.save(); return
        a, b = ipaddress.ip_address(gre_sip), ipaddress.ip_address(gre_dip)
        if a.version != b.version: sys.exit(f"session {idx}: GRE source {gre_sip} and destination {gre_dip} differ in IP version")
        v6 = a.version == 6
        self.write(TBL["sess"], base, (0 if v6 else int(b) << 96 | int(a) << 64) | ip2int(vtep_ip) << 32 | (vni & 0xFFFFFF) << 8 | int(v6))
        self.write(TBL["sess"], base | 1, mac2int(rmac) << 80 | mac2int(vtep_mac) << 32 | ((int(sa) & 255) << 1 | 1 if sa is not None else 0))
        self.write(TBL["sess"], base | 2, int(a) if v6 else 0); self.write(TBL["sess"], base | 3, int(b) if v6 else 0)
        self.st["sess"][str(idx)] = dict(vtep_ip=vtep_ip, vtep_mac=vtep_mac, vni=vni, rmac=rmac, gre_sip=gre_sip, gre_dip=gre_dip, sa=sa); self.save()
    # ---- entries ----
    def vlan(self, vid, valid=1, l3=0, punt=0, vrf=0, l2vni=0, svi="0.0.0.0", flood=None):
        """flood = start slot of the VLAN's flood list (table 12); None = the list programmed with flood() for this VLAN, if any"""
        fl = self.st["flood"].get(str(vid))
        if flood is None and fl and fl["n"]: flood = fl["start"]
        fv = 1 if flood is not None else 0; fidx = flood or 0
        e = (valid & 1) | (l3 & 1) << 1 | (punt & 1) << 2 | fv << 3 | (fidx & 0xFFF) << 4 | (vrf & 255) << 16 | (l2vni & 0xFFFFFF) << 24 | ip2int(svi) << 48
        self.write(TBL["vlan"], vid, e if valid else 0)
        if valid: self.st["vlan"][str(vid)] = dict(l3=l3, punt=punt, vrf=vrf, l2vni=l2vni, svi=svi, flood=flood)
        else: self.st["vlan"].pop(str(vid), None)
        self.save()
    def flood(self, vid, entries, delete=False):
        """BUM flood list of a VLAN: entries = [(vtep ip, underlay mac)], programmed as a contiguous run in table 12 (the last
        entry flagged); the VLAN entry is rewritten to point at it. Runs are allocated first-fit and kept while the list only
        changes contents; a list that grows past its run moves to a new run before the old one is freed."""
        key = str(vid); old = self.st["flood"].get(key); n = 0 if delete else len(entries)
        used = set()
        for k, f in self.st["flood"].items():
            if k != key: used.update(range(f["start"], f["start"] + f["n"]))
        def fits(start, n): return start + n <= FLOOD_SLOTS and not any(s in used for s in range(start, start + n))
        if n == 0: start = None
        elif old and fits(old["start"], n): start = old["start"]
        else:
            start = next((s for s in range(1, FLOOD_SLOTS) if fits(s, n)), None)
            if start is None: raise SystemExit(f"flood list {vid}: no run of {n} free slots")
        for i, (ip, mac) in enumerate([] if n == 0 else entries):
            self.write(TBL["flood"], start + i, ip2int(ip) | mac2int(mac) << 32 | 1 << 80 | (1 if i == n - 1 else 0) << 81)
        if n: self.st["flood"][key] = dict(start=start, n=n, list=[[ip, mac] for ip, mac in entries])
        else: self.st["flood"].pop(key, None)
        v = self.st["vlan"].get(key)
        if v: self.vlan(vid, 1, v["l3"], v["punt"], v["vrf"], v["l2vni"], v["svi"], None)          # points at the new run (or none)
        if old:                                                                                     # free what the new run does not reuse
            for s in range(old["start"], old["start"] + old["n"]):
                if start is None or not (start <= s < start + n): self.write(TBL["flood"], s, 0)
        self.save()
    def _way(self, kind, key, nways_idx):
        """pick the way for a hashed key: existing entry, else a free slot (way 0 preferred)"""
        occ = {tuple(v["slot"]): k for k, v in self.st[kind].items()}
        for w, idx in enumerate(nways_idx):
            if occ.get((w, idx)) == key: return w, idx
        for w, idx in enumerate(nways_idx):
            if (w, idx) not in occ: return w, idx
        raise SystemExit(f"{kind}: both hash slots taken for {key} (slots {nways_idx})")
    def mac(self, bd, mac, remote=None, vid=0, delete=False):
        key = (mac2int(mac) << 16) | (bd & 0xFFF); h = crc(key, 8); keyname = f"{bd}/{mac}"
        if delete:
            ent = self.st["mac"].pop(keyname, None)
            if ent: self.write(TBL["mac0"] + ent["slot"][0], ent["slot"][1], 0); self.save()
            return
        w, idx = self._way("mac", keyname, (h & 2047, (h >> 16) & 2047))
        e = key | 1 << 64 | (1 if remote is not None else 0) << 65 | ((remote or 0) & 255) << 72 | (vid & 0xFFF) << 80
        self.write(TBL["mac0"] + w, idx, e)
        self.st["mac"][keyname] = dict(slot=[w, idx], remote=remote, vid=vid); self.save()
    def vni(self, vni, l3=False, vid=0, vrf=0, delete=False):
        h = crc(vni, 4); keyname = str(vni)
        if delete:
            ent = self.st["vni"].pop(keyname, None)
            if ent: self.write(TBL["vni0"] + ent["slot"][0], ent["slot"][1], 0); self.save()
            return
        w, idx = self._way("vni", keyname, (h & 511, (h >> 16) & 511))
        e = (vni & 0xFFFFFF) | 1 << 24 | (1 if l3 else 0) << 25 | (vid & 0xFFF) << 28 | (vrf & 255) << 40
        self.write(TBL["vni0"] + w, idx, e)
        self.st["vni"][keyname] = dict(slot=[w, idx], l3=l3, vid=vid, vrf=vrf); self.save()
    def vtep(self, idx, ip="0.0.0.0", mac="00:00:00:00:00:00", delete=False):
        self.write(TBL["vtep"], idx, 0 if delete else ip2int(ip) | mac2int(mac) << 32)
        if delete: self.st["vtep"].pop(str(idx), None)
        else: self.st["vtep"][str(idx)] = dict(ip=ip, mac=mac)
        self.save()
    def route(self, vrf, prefix, nh=0, delete=False):
        if ":" in prefix: return self.route6(vrf, prefix, nh, delete)
        net = ipaddress.IPv4Network(prefix, strict=False); ln = net.prefixlen; keyname = f"{vrf}/{net}"
        if ln == 0: return self.default(vrf, nh, delete)
        if ln < 8: raise SystemExit("prefix lengths 8..32 (or 0 = default) are supported")
        h = crc(int(net.network_address) | vrf << 32 | ln << 40, 8); idx = h & 511
        if delete:
            ent = self.st["route"].pop(keyname, None)
            if ent: self.write(TBL["route"], (ln - 8) << 9 | idx, 0); self.save()
            return
        occ = {v["slot"]: k for k, v in self.st["route"].items()}
        if occ.get((ln - 8) << 9 | idx, keyname) != keyname: raise SystemExit(f"route slot collision: {keyname} vs {occ[(ln - 8) << 9 | idx]}")
        e = int(net.network_address) | (vrf & 255) << 32 | ln << 40 | 1 << 48 | (nh & 0xFFF) << 52
        self.write(TBL["route"], (ln - 8) << 9 | idx, e)
        self.st["route"][keyname] = dict(slot=(ln - 8) << 9 | idx, nh=nh); self.save()
    def route6(self, vrf, prefix, nh=0, delete=False):
        """IPv6 route; a prefix length without a table is expanded into the next supported length (at most 256 entries)"""
        net = ipaddress.IPv6Network(prefix, strict=False); ln = net.prefixlen; keyname = f"{vrf}/{net}"
        if ln == 0: return self.default6(vrf, nh, delete)
        tl = next((l for l in L6 if l >= ln), None)
        if tl is None or tl - ln > 8: raise SystemExit(f"IPv6 prefix length {ln}: no table and too many entries to expand")
        if delete:
            ent = self.st["route6"].pop(keyname, None)
            if ent:
                for slot in ent["slots"]: self.write(TBL["rt6lo"], 0, 0); self.write(TBL["rt6hi"], slot, 0)
                self.save()
            return
        slots = []
        for sub in net.subnets(new_prefix=tl):
            idx = crc(key6(tl, vrf, int(sub.network_address)), 8) & 511; slot = L6.index(tl) << 9 | idx
            occ = {sl: k for k, v in self.st["route6"].items() for sl in v["slots"]}
            if occ.get(slot, keyname) != keyname: raise SystemExit(f"IPv6 route slot collision: {keyname} vs {occ[slot]}")
            self.write(TBL["rt6lo"], 0, int(sub.network_address))
            self.write(TBL["rt6hi"], slot, (vrf & 255) | tl << 8 | 1 << 16 | (nh & 0xFFF) << 20)
            slots.append(slot)
        self.st["route6"][keyname] = dict(slots=slots, nh=nh); self.save()
    def default6(self, vrf, nh=0, delete=False):
        self.write(TBL["default6"], vrf, 0 if delete else (1 | (nh & 0xFFF) << 4))
        if delete: self.st["default6"].pop(str(vrf), None)
        else: self.st["default6"][str(vrf)] = dict(nh=nh)
        self.save()
    def default(self, vrf, nh=0, delete=False):
        self.write(TBL["default"], vrf, 0 if delete else (1 | (nh & 0xFFF) << 4))
        if delete: self.st["default"].pop(str(vrf), None)
        else: self.st["default"][str(vrf)] = dict(nh=nh)
        self.save()
    def nh(self, idx, typ="punt", vid=0, dmac="00:00:00:00:00:00", vtep=0, vni=0, delete=False):
        e = NH_TYPES[typ] | (vid & 0xFFF) << 4 | mac2int(dmac) << 16 | (vtep & 255) << 64 | (vni & 0xFFFFFF) << 72
        self.write(TBL["nh"], idx, 0 if delete else e)
        if delete: self.st["nh"].pop(str(idx), None)
        else: self.st["nh"][str(idx)] = dict(type=typ, vid=vid, dmac=dmac, vtep=vtep, vni=vni)
        self.save()
    # ---- feedback from the forwarding engine (NIC side) ----
    def activity(self):
        """capture and clear both activity bitmaps; returns (local MAC keys 'bd/mac', /32 route keys 'vrf/ip/32') seen as source"""
        b = self.b; bits = {}
        for w in range(160):
            b.wr(GLB["actaddr"], w); b.wr(GLB["actctl"], b.rd(GLB["actctl"]) ^ 1); b.rd(GLB["actctl"])   # the read orders the toggle before the next read
            v = b.rd(GLB["actq"])
            if v: bits[w] = v
        macs = [k for k, e in self.st["mac"].items() if e.get("remote") is None and bits.get((e["slot"][0] * 2048 + e["slot"][1]) >> 5, 0) >> ((e["slot"][0] * 2048 + e["slot"][1]) & 31) & 1]
        rts = [k for k, e in self.st["route"].items() if e["slot"] >> 9 == 24 and bits.get(128 + ((e["slot"] & 511) >> 5), 0) >> (e["slot"] & 31) & 1]
        rts += [k for k, e in self.st["route6"].items() if e["slots"][0] >> 9 == 15 and bits.get(144 + ((e["slots"][0] & 511) >> 5), 0) >> (e["slots"][0] & 31) & 1]
        return macs, rts
    def learn(self, limit=64):
        """pop the learn FIFO; returns [(vid, mac)]"""
        b = self.b; out = []
        while len(out) < limit:
            hi = b.rd(GLB["learnhi"])
            if not hi >> 31: break
            lo = b.rd(GLB["learnlo"]); out.append(((hi >> 16) & 0xFFF, int2mac(((hi & 0xFFFF) << 32) | lo)))
            b.wr(GLB["actctl"], b.rd(GLB["actctl"]) ^ 2); b.rd(GLB["actctl"])
        return out
    def load(self, cfg, b):
        if "gw_mac" in cfg: m = mac2int(cfg["gw_mac"]); b.wr(GLB["gwmaclo"], m & 0xFFFFFFFF); b.wr(GLB["gwmachi"], m >> 32)
        if "my_ip" in cfg: b.wr(GLB["myip"], ip2int(cfg["my_ip"]))
        if "ctl" in cfg:
            c = b.rd(GLB["ctl"]); c = (c & ~0x7FFF) | (cfg["ctl"][0] & 0xFFF) | ((cfg["ctl"][1] & 7) << 12 if len(cfg["ctl"]) > 1 else 0); b.wr(GLB["ctl"], c)
        for v in cfg.get("vteps", []): self.vtep(v["idx"], v["ip"], v["mac"])
        for v in cfg.get("vlans", []): self.vlan(v["vid"], 1, v.get("l3", 0), v.get("punt", 0), v.get("vrf", 0), v.get("l2vni", 0), v.get("svi", "0.0.0.0"), v.get("flood"))
        for v in cfg.get("floods", []): self.flood(v["vid"], [(e["ip"], e["mac"]) for e in v["list"]])
        for v in cfg.get("vnis", []): self.vni(v["vni"], v.get("l3", False), v.get("vid", 0), v.get("vrf", 0))
        for v in cfg.get("nhs", []): self.nh(v["idx"], v["type"], v.get("vid", 0), v.get("dmac", "00:00:00:00:00:00"), v.get("vtep", 0), v.get("vni", 0))
        for v in cfg.get("routes", []): self.route(v["vrf"], v["prefix"], v["nh"])
        for v in cfg.get("macs", []): self.mac(v["bd"], v["mac"], v.get("remote"), v.get("vid", 0))
        for v in cfg.get("sessions", []): self.session(**v)
        for v in cfg.get("sas", []): self.sa(**v)
        for v in cfg.get("acls", []): self.acl(**v)
        for k, bit in (("punt", 16), ("fwd", 17), ("resp", 18), ("mirror", 19), ("crypto", 20)):
            if k in cfg: c = b.rd(GLB["ctl"]); b.wr(GLB["ctl"], (c & ~(1 << bit)) | (int(cfg[k]) << bit))
        if "punt_limit" in cfg:
            for reg, v in plim_regs(int(cfg["punt_limit"])).items(): b.wr(GLB[reg], v)

def status(b, s):
    base = SIDE[s]; rd = lambda r, i=0: b.rd(base + REG[r] + 16 * i)
    st = rd("lstat"); ctl = rd("lctl"); al = rd("align")
    if s == "n":
        c = b.rd(GLB["ctl"]); m = (b.rd(GLB["gwmachi"]) << 32) | b.rd(GLB["gwmaclo"])
        print(f"gateway MAC {int2mac(m)}  VTEP IP {ipaddress.IPv4Address(b.rd(GLB['myip']))}  control VLAN {c & 0xFFF} pcp {(c >> 12) & 7}  "
              f"punt/inject {'ON' if c >> 16 & 1 else 'off'}  forwarding {'ON' if c >> 17 & 1 else 'off (pass-through)'}  ARP/ND responder {'ON' if c >> 18 & 1 else 'off'}  mirroring {'ON' if c >> 19 & 1 else 'off'}  ESP {'ON' if c >> 20 & 1 else 'off'}  "
              f"punt limit n/q {plim_pps(b.rd(GLB['plimn']), 'n'):.0f}/{plim_pps(b.rd(GLB['plimq']), 'q'):.0f} frames/s")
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
    fd = rd('fdbg')
    print(f"  fwd: L2 {rd('fl2')}  routed {rd('fl3')}  decap->vlan {rd('fdcp')}  punted {rd('punt')}  injected {rd('inject')}  flooded {rd('flood')}  dropped {rd('fdrp')} (table misses {rd('fmiss')})  "
          f"answered {rd('resp')}  rate-limited {rd('rlim')}  mirrored {rd('mir')} (mirror fifo in {rd('min')} drops {rd('mdrop')})  result underflows {fd >> 16}"
          + (f"\n  ESP: encrypted {rd('etx')}  decrypted {rd('erx')}  bad ICV {rd('ebad')}  decrypt input overflows {rd('eovf')}" if s == "q" else "")
          + (f"  learn FIFO drops {(fd >> 8) & 255}  head {'valid' if b.rd(GLB['learnhi']) >> 31 else 'empty'}" if s == "n" else ""))
    print(f"  editor (this TX): frames {rd('ef')}  dropped {rd('edrop')}  encapsulated {rd('eenc')}  decapsulated {rd('edec')}" + (f"   hairpin fifo: in {b.rd(GLB['hin'])} drops {b.rd(GLB['hdrop'])} level {b.rd(GLB['hlvl'])} out {b.rd(GLB['hout'])}" if s == "n"
          else f"   BUM replicator: copies {rd('rcop')}  dropped: too long {rd('rdrop') >> 16} empty list {rd('rdrop') & 0xFFFF}"))
    td = rd('txdbg'); fdb = rd('ffdbg')
    print(f"  tx_mac: st {td & 3} holding {td >> 2 & 1} blocked {td >> 3 & 1} pz_pend {td >> 4 & 1} pz_act {td >> 5 & 1} inframe {td >> 6 & 1} gv {td >> 7 & 1} hold_q {td >> 16}   "
          f"fifo: used {fdb >> 19} full {fdb >> 15 & 1} tokfull {fdb >> 14 & 1} empty {fdb >> 13 & 1} tokempty {fdb >> 12 & 1} inframe {fdb >> 3 & 1} tokwait {fdb & 7}")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", choices=("n", "q")); ap.add_argument("--watch", action="store_true"); ap.add_argument("--capture", action="store_true")
    ap.add_argument("--clear", action="store_true"); ap.add_argument("--xreset", action="store_true")
    ap.add_argument("--lpbk", type=lambda s: int(s, 0)); ap.add_argument("--rxinv", type=lambda s: int(s, 0)); ap.add_argument("--txinv", type=lambda s: int(s, 0))
    ap.add_argument("--no-am", type=int, choices=(0, 1), dest="no_am"); ap.add_argument("--pause", type=int, choices=(0, 1), help="PAUSE generation on/off")
    ap.add_argument("--gw-mac", dest="gwmac", help="anycast gateway / router MAC (= control VF MAC), e.g. 02:ca:7a:00:00:10")
    ap.add_argument("--my-ip", dest="myip", help="local VTEP IP")
    ap.add_argument("--ctl", nargs="+", metavar="X", help="control VLAN: VID [PCP]")
    ap.add_argument("--punt", type=int, choices=(0, 1), help="punt/inject enable"); ap.add_argument("--fwd", type=int, choices=(0, 1), help="forwarding (tables) enable; 0 = transparent pass-through")
    ap.add_argument("--resp", type=int, choices=(0, 1), help="ARP/ND responder for the anycast gateway (SVI addresses / self routes)")
    ap.add_argument("--mirror", type=int, choices=(0, 1), help="mirroring (ACL -> GRE over the mirror L3VNI) enable")
    ap.add_argument("--crypto", type=int, choices=(0, 1), help="ESP engines (AES-256-GCM) enable")
    ap.add_argument("--sa", nargs=4, metavar=("IDX", "KEYHEX", "SALT", "SPI"), help="ESP SA: AES-256 key (64 hex), salt, SPI (spi & 255 must equal IDX for decryption)")
    ap.add_argument("--sa-del", type=int, metavar="IDX", dest="sa_del")
    ap.add_argument("--mirror-rule", nargs="+", metavar="X", dest="mrule", help="IDX [side=nic|fabric|any ver=0|4|6 src=IP/LEN dst=IP/LEN proto=N sport=N dport=N vni=N action=mirror|encrypt idx=N]")
    ap.add_argument("--mirror-rule-del", type=int, metavar="IDX", dest="mrule_del")
    ap.add_argument("--mirror-session", nargs="+", metavar="X", dest="msess", help="IDX VTEPIP VTEPMAC VNI RMAC GRESRC GREDST [SA]  (SA: ESP-protect the GRE with that SA)")
    ap.add_argument("--mirror-session-del", type=int, metavar="IDX", dest="msess_del")
    ap.add_argument("--punt-limit", type=int, dest="plim", metavar="PPS", help="punt rate limit per side, frames/s (0 = off)")
    ap.add_argument("--tables-clear", action="store_true", dest="tclear", help="zero all tables")
    ap.add_argument("--tables", action="store_true", help="print the programmed entries (state file)")
    ap.add_argument("--vlan", nargs="+", metavar="X", help="VID [l3=0|1 punt=0|1 vrf=N l2vni=N svi=IP flood=LISTSTART]"); ap.add_argument("--vlan-del", type=int, metavar="VID")
    ap.add_argument("--flood", nargs=2, metavar=("VID", "IP,IP,..."), help="BUM flood list (VTEP IPs with VTEP entries)"); ap.add_argument("--flood-del", type=int, metavar="VID")
    ap.add_argument("--mac", nargs="+", metavar="X", help="BD MAC local VID | BD MAC remote VTEPIDX"); ap.add_argument("--mac-del", nargs=2, metavar=("BD", "MAC"))
    ap.add_argument("--vni", nargs=3, metavar=("VNI", "l2|l3", "VID|VRF")); ap.add_argument("--vni-del", type=int, metavar="VNI")
    ap.add_argument("--vtep", nargs=3, metavar=("IDX", "IP", "MAC"))
    ap.add_argument("--route", nargs=3, metavar=("VRF", "PREFIX/LEN", "NH")); ap.add_argument("--route-del", nargs=2, metavar=("VRF", "PREFIX/LEN")); ap.add_argument("--default", nargs=2, metavar=("VRF", "NH")); ap.add_argument("--default6", nargs=2, metavar=("VRF", "NH"))
    ap.add_argument("--nh", nargs="+", metavar="X", help="IDX punt | IDX drop | IDX local VID DMAC | IDX remote VTEPIDX VNI DMAC")
    ap.add_argument("--load", metavar="FILE", help="JSON topology file")
    ap.add_argument("--activity", action="store_true", help="capture + clear the activity bitmaps (local MACs, neighbour /32 routes)"); ap.add_argument("--learn", action="store_true", help="pop the learn FIFO")
    ap.add_argument("--retimer-rate", choices=("10.3125", "10.9375", "12.5", "bypass", "retimed"), help="program the DS250DF810 on bus 1 (volatile: redo after every power cycle)"); ap.add_argument("--retimer", action="store_true", help="dump retimer registers"); ap.add_argument("--ltr", type=lambda s: int(s, 0)); ap.add_argument("--ltd", type=lambda s: int(s, 0))
    a = ap.parse_args()
    b = t.Bar0(t.find_device())
    if b.rd(0x10) != 0xCA7A0001: sys.exit("magic mismatch")
    if b.rd(0x40) != SYSID: sys.exit(f"sysid 0x{b.rd(0x40):08x}: not the bitw (evpn) bitstream")
    if a.retimer or a.retimer_rate:
        t.BUS = 1; i2c = t.I2C(b, 0x200, clk_hz=100_000_000); t.retimer(i2c, a.retimer_rate); return
    if a.gwmac:
        m = int(a.gwmac.replace(":", ""), 16); b.wr(GLB["gwmaclo"], m & 0xFFFFFFFF); b.wr(GLB["gwmachi"], m >> 32); print(f"gateway MAC {a.gwmac}")
    if a.myip: b.wr(GLB["myip"], ip2int(a.myip)); print(f"VTEP IP {a.myip}")
    if a.ctl or a.punt is not None or a.fwd is not None or a.resp is not None or a.mirror is not None or a.crypto is not None:
        c = b.rd(GLB["ctl"])
        if a.ctl: c = (c & ~0x7FFF) | (int(a.ctl[0], 0) & 0xFFF) | ((int(a.ctl[1], 0) & 7) << 12 if len(a.ctl) > 1 else 0)
        if a.punt is not None: c = (c & ~(1 << 16)) | (a.punt << 16)
        if a.fwd is not None: c = (c & ~(1 << 17)) | (a.fwd << 17)
        if a.resp is not None: c = (c & ~(1 << 18)) | (a.resp << 18)
        if a.mirror is not None: c = (c & ~(1 << 19)) | (a.mirror << 19)
        if a.crypto is not None: c = (c & ~(1 << 20)) | (a.crypto << 20)
        b.wr(GLB["ctl"], c); print(f"control VLAN {c & 0xFFF} pcp {(c >> 12) & 7} punt {'on' if c >> 16 & 1 else 'off'} forwarding {'on' if c >> 17 & 1 else 'off'} responder {'on' if c >> 18 & 1 else 'off'}")
    if a.plim is not None:
        for reg, v in plim_regs(a.plim).items(): b.wr(GLB[reg], v)
        print(f"punt limit n/q {plim_pps(b.rd(GLB['plimn']), 'n'):.0f}/{plim_pps(b.rd(GLB['plimq']), 'q'):.0f} frames/s")
    tb = Tables(b); did_tables = False
    if a.tclear: tb.clear(); print("all tables cleared"); did_tables = True
    if a.load: tb.load(json.load(open(a.load)), b); print(f"loaded {a.load}"); did_tables = True
    if a.vtep: tb.vtep(int(a.vtep[0], 0), a.vtep[1], a.vtep[2]); did_tables = True
    if a.vlan:
        kw = dict(kv.split("=", 1) for kv in a.vlan[1:]); fl = kw.get("flood")
        tb.vlan(int(a.vlan[0], 0), 1, int(kw.get("l3", 0)), int(kw.get("punt", 0)), int(kw.get("vrf", 0)), int(kw.get("l2vni", 0)), kw.get("svi", "0.0.0.0"), int(fl) if fl is not None else None); did_tables = True
    if a.vlan_del is not None: tb.vlan(a.vlan_del, 0); did_tables = True
    if a.flood:
        macs = {v["ip"]: v["mac"] for v in tb.st["vtep"].values()}
        ips = [ip for ip in a.flood[1].split(",") if ip]
        missing = [ip for ip in ips if ip not in macs]
        if missing: sys.exit(f"no VTEP entry for {missing} (--vtep first)")
        tb.flood(int(a.flood[0], 0), [(ip, macs[ip]) for ip in ips]); did_tables = True
    if a.flood_del is not None: tb.flood(a.flood_del, [], delete=True); did_tables = True
    if a.vni: tb.vni(int(a.vni[0], 0), a.vni[1] == "l3", int(a.vni[2], 0) if a.vni[1] == "l2" else 0, int(a.vni[2], 0) if a.vni[1] == "l3" else 0); did_tables = True
    if a.vni_del is not None: tb.vni(a.vni_del, delete=True); did_tables = True
    if a.mac:
        if a.mac[2] == "remote": tb.mac(int(a.mac[0], 0), a.mac[1], remote=int(a.mac[3], 0))
        else: tb.mac(int(a.mac[0], 0), a.mac[1], vid=int(a.mac[3], 0))
        did_tables = True
    if a.mac_del: tb.mac(int(a.mac_del[0], 0), a.mac_del[1], delete=True); did_tables = True
    if a.nh:
        idx, typ = int(a.nh[0], 0), a.nh[1]
        if typ == "local": tb.nh(idx, typ, vid=int(a.nh[2], 0), dmac=a.nh[3])
        elif typ == "remote": tb.nh(idx, typ, vtep=int(a.nh[2], 0), vni=int(a.nh[3], 0), dmac=a.nh[4])
        else: tb.nh(idx, typ)
        did_tables = True
    if a.route: tb.route(int(a.route[0], 0), a.route[1], int(a.route[2], 0)); did_tables = True
    if a.route_del: tb.route(int(a.route_del[0], 0), a.route_del[1], delete=True); did_tables = True
    if a.default: tb.default(int(a.default[0], 0), int(a.default[1], 0)); did_tables = True
    if a.default6: tb.default6(int(a.default6[0], 0), int(a.default6[1], 0)); did_tables = True
    if a.mrule:
        kw = dict(kv.split("=", 1) for kv in a.mrule[1:]); iv = lambda k: int(kw[k], 0) if k in kw else None
        tb.acl(int(a.mrule[0], 0), kw.get("side", "any"), {0: 0, 4: 1, 6: 2}[int(kw.get("ver", 0))], kw.get("src"), kw.get("dst"), iv("proto"), iv("sport"), iv("dport"), iv("vni"), kw.get("action", "mirror"), iv("idx") or iv("sess") or 0); did_tables = True
    if a.sa: tb.sa(int(a.sa[0], 0), a.sa[1], int(a.sa[2], 0), int(a.sa[3], 0)); did_tables = True
    if a.sa_del is not None: tb.sa(a.sa_del, delete=True); did_tables = True
    if a.mrule_del is not None: tb.acl(a.mrule_del, delete=True); did_tables = True
    if a.msess: tb.session(int(a.msess[0], 0), a.msess[1], a.msess[2], int(a.msess[3], 0), a.msess[4], a.msess[5], a.msess[6], int(a.msess[7], 0) if len(a.msess) > 7 else None); did_tables = True
    if a.msess_del is not None: tb.session(a.msess_del, delete=True); did_tables = True
    if a.activity: m, r = tb.activity(); print(f"active MACs: {m}\nactive /32 routes: {r}"); did_tables = True
    if a.learn: print(f"learned: {tb.learn()}"); did_tables = True
    if a.tables: print(json.dumps(tb.st, indent=1)); return
    if did_tables: return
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
        if a.clear: ctl ^= 1 << 17
        b.wr(base + REG["lctl"], ctl)
        if a.xreset:
            b.wr(base + REG["lctl"], ctl | 1 << 14); time.sleep(0.1); b.wr(base + REG["lctl"], ctl); time.sleep(0.5); print(f"side {s}: transceiver reset pulsed")
    if a.clear: time.sleep(0.3)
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
