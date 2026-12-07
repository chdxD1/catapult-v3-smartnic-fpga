#!/usr/bin/env python3
"""evpnd - keeps the bitw lookup tables equal to the kernel forwarding state of the gateway namespace.

FRR (zebra + bgpd, EVPN) runs in the gateway namespace behind the control VLAN and programs the kernel the usual Linux
way; this daemon watches netlink and mirrors the result into the card:

  kernel (gateway namespace)                                   card table
  --------------------------------------------------------     ------------------------------------------------
  bridge brX  with ports ctl.V (VLAN sub-device) + vxlanN   -> VLAN V: l2vni N, vrf (bridge's master), svi (bridge IP)
                                                               VNI N -> L2, VID V
  bridge brY  with port vxlanM, master vrf                  -> VNI M -> L3, vrf        (the VRF's L3VNI)
  FDB entry MAC on ctl.V (learned from punted frames)       -> MAC (V, MAC) local
  FDB entry MAC dev vxlanN dst IP (type-2 from FRR)         -> MAC (V, MAC) remote via VTEP(IP)
  route in the VRF table via gateway G dev brY (L3VNI)      -> route -> next hop remote (VTEP of RMAC, L3VNI, RMAC)
  route in the VRF table via gateway G dev brX (SVI)        -> route -> next hop local (V, MAC of G) / remote via L2VNI
  neighbour G on brX (ARP / ND)                             -> route G/32 or G/128 -> next hop local (V, MAC)
  IPv6: the same (16 prefix-length tables, others expanded); local routes (SVI addresses, link-local included) -> next
    hop "self" (punted like any local address; the card answers neighbour solicitations for them, ARP for the SVI IPv4)
  connected / unresolved / anything else                    -> punt;  blackhole -> drop
  VTEP IP                                                   -> VTEP entry (IP, MAC of the underlay next hop)
  FDB entries 00:00:00:00:00:00 dev vxlanN dst IP (type-3)  -> flood list of VLAN V (hardware ingress replication of BUM)

BUM from the workloads is replicated by the card (one VXLAN copy per VTEP of the VLAN's flood list) and punted once; the
kernel must not flood the punted copy back into the vxlan device (bridge port isolation on ctl.V and vxlanN, see
evpn_frr.sh) - its own BUM (ARP/ND requests of the SVI) still goes through the vxlan device. Feedback from the card: the learn FIFO ({vid, mac} of unknown or moved source MACs) becomes a
dynamic FDB entry on ctl.V (-> FRR advertises it, the next sync programs it); every --refresh seconds the activity
bitmaps refresh the FDB entries (ageing) and the SVI neighbours (reachable) of the MACs / IPs seen as source. Everything is recomputed from a fresh dump after each netlink event (debounced) and diffed against
the state file bitw.py keeps, so only changed entries are written.

  sudo ip netns exec gw tools/evpnd.py [--my-ip IP] [--ctl-vid 4000] [--once] [--dry-run] [-v]
"""
import json, argparse, importlib.util, ipaddress, os, select, socket, subprocess, sys, time
from pyroute2 import IPRoute
HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("bitw", os.path.join(HERE, "bitw.py"))
bitw = importlib.util.module_from_spec(spec); spec.loader.exec_module(bitw)
AF_BRIDGE = 7
NUD_VALID = 0x02 | 0x04 | 0x08 | 0x10 | 0x40 | 0x80      # reachable stale delay probe noarp permanent
NUD_PERMANENT = 0x80
RTN_UNICAST, RTN_LOCAL, RTN_BLACKHOLE = 1, 2, 6
ZERO_MAC = "00:00:00:00:00:00"

def log(*a): print(time.strftime("%H:%M:%S"), *a, flush=True)
def sh(*cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode: log(f"  ! {' '.join(cmd)}: {r.stderr.strip()}")

class Kernel:
    """one snapshot of the gateway namespace, interpreted as the EVPN model above"""
    def __init__(self, ipr, my_ip, ctl_vid, verbose=False):
        self.warn = []
        links = {l["index"]: l for l in ipr.get_links()}
        self.name = {i: l.get_attr("IFLA_IFNAME") for i, l in links.items()}
        kind, data, master, link, mac = {}, {}, {}, {}, {}
        for i, l in links.items():
            li = l.get_attr("IFLA_LINKINFO")
            kind[i] = li.get_attr("IFLA_INFO_KIND") if li else None
            data[i] = li.get_attr("IFLA_INFO_DATA") if li else None
            master[i] = l.get_attr("IFLA_MASTER"); link[i] = l.get_attr("IFLA_LINK"); mac[i] = l.get_attr("IFLA_ADDRESS")
        addrs = {}
        for a in ipr.get_addr(family=socket.AF_INET):
            addrs.setdefault(a["index"], []).append((a.get_attr("IFA_ADDRESS"), a["prefixlen"]))
        self.addr6 = {}
        for a in ipr.get_addr(family=socket.AF_INET6):
            ip = ipaddress.IPv6Address(a.get_attr("IFA_ADDRESS"))
            if not ip.is_link_local: self.addr6.setdefault(a["index"], []).append(str(ip))
        # VTEP IP and control interface
        vx_local = {data[i].get_attr("IFLA_VXLAN_LOCAL") for i in links if kind[i] == "vxlan" and data[i]} - {None}
        self.my_ip = my_ip or (sorted(vx_local)[0] if vx_local else None)
        if not self.my_ip: raise SystemExit("no VTEP IP (--my-ip, or a vxlan device with 'local')")
        self.ctl = next((i for i, al in addrs.items() if any(a == self.my_ip for a, _ in al)), None)
        if self.ctl is None: raise SystemExit(f"no interface carries the VTEP IP {self.my_ip}")
        self.gw_mac = mac[self.ctl]
        self.ctl_vid = ctl_vid if ctl_vid is not None else (data[self.ctl].get_attr("IFLA_VLAN_ID") if kind[self.ctl] == "vlan" else 0)
        # VRFs: table id -> index 1.. (default VRF/main table = 0)
        self.vrf_table = {i: data[i].get_attr("IFLA_VRF_TABLE") for i in links if kind[i] == "vrf"}
        self.vrf_idx = {254: 0}
        for i in sorted(self.vrf_table, key=lambda i: self.name[i]):
            self.vrf_idx[self.vrf_table[i]] = len(self.vrf_idx)
        self.vrf_of_link = {i: self.vrf_idx.get(self.vrf_table[master[i]]) if master[i] in self.vrf_table else 0 for i in links}
        # bridges -> bridge domains
        self.l2 = {}      # bridge ifindex -> dict(vid, vni, vxlan, port, vrf, svi)
        self.l3 = {}      # bridge ifindex -> dict(vni, vxlan, vrf)
        self.vxlan_bd = {}  # vxlan ifindex -> bridge ifindex
        self.port_bd = {}   # ctl.V ifindex -> bridge ifindex
        for b in links:
            if kind[b] != "bridge": continue
            ports = [i for i in links if master[i] == b]
            vp = [i for i in ports if kind[i] == "vlan" and link[i] == self.ctl]
            xp = [i for i in ports if kind[i] == "vxlan"]
            vrf = self.vrf_of_link[b]; svi = next((a for a, _ in addrs.get(b, [])), None)
            if vp:
                vid = data[vp[0]].get_attr("IFLA_VLAN_ID"); vni = data[xp[0]].get_attr("IFLA_VXLAN_ID") if xp else 0
                self.l2[b] = dict(vid=vid, vni=vni, vxlan=xp[0] if xp else None, port=vp[0], vrf=vrf, svi=svi)
                self.port_bd[vp[0]] = b
                if xp: self.vxlan_bd[xp[0]] = b
                if len(vp) > 1 or len(xp) > 1: self.warn.append(f"{self.name[b]}: more than one VLAN/vxlan port, using {self.name[vp[0]]}/{self.name[xp[0]] if xp else '-'}")
            elif xp and master[b] in self.vrf_table:
                self.l3[b] = dict(vni=data[xp[0]].get_attr("IFLA_VXLAN_ID"), vxlan=xp[0], vrf=vrf); self.vxlan_bd[xp[0]] = b
        self.l3_of_vrf = {d["vrf"]: b for b, d in self.l3.items()}
        # neighbours: IPv4 per (ifindex, ip) -> mac ; bridge FDB
        self.neigh = {}
        for n in ipr.get_neighbours(family=socket.AF_INET) + ipr.get_neighbours(family=socket.AF_INET6):
            ip = n.get_attr("NDA_DST"); m = n.get_attr("NDA_LLADDR")
            if n["state"] & NUD_VALID and m and ip and not ipaddress.ip_address(ip).is_multicast and not int(m[:2], 16) & 1:
                self.neigh[(n["ifindex"], ip)] = (m, n["state"])
        self.fdb_local = {}    # (bridge, mac) -> True
        self.fdb_remote = {}   # (vxlan ifindex, mac) -> remote ip
        self.flood = {}        # vxlan ifindex -> set of remote VTEP ips (all-zero FDB entries = type-3 routes / static remote)
        for n in ipr.get_neighbours(family=AF_BRIDGE):
            m = n.get_attr("NDA_LLADDR"); i = n["ifindex"]; dst = n.get_attr("NDA_DST")
            if m == ZERO_MAC and i in self.vxlan_bd and dst: self.flood.setdefault(i, set()).add(dst); continue
            if not m or m == ZERO_MAC or m == self.gw_mac: continue
            if i in self.vxlan_bd and dst: self.fdb_remote[(i, m)] = dst
            elif i in self.port_bd and not n["state"] & NUD_PERMANENT: self.fdb_local[(self.port_bd[i], m)] = True
        # routes per VRF table
        self.routes = []   # (vrf idx, network, hops, type); IPv6 local routes (the SVI addresses) are kept -> punt entries
        for r in ipr.get_routes(family=socket.AF_INET) + ipr.get_routes(family=socket.AF_INET6):
            tbl = r.get_attr("RTA_TABLE") or r["table"]; v6 = r["family"] == socket.AF_INET6
            if tbl not in self.vrf_idx or r["type"] not in ((RTN_UNICAST, RTN_LOCAL, RTN_BLACKHOLE) if v6 else (RTN_UNICAST, RTN_BLACKHOLE)): continue
            dst = r.get_attr("RTA_DST") or ("::" if v6 else "0.0.0.0")
            net = ipaddress.ip_network(f"{dst}/{r['dst_len']}", strict=False)
            if v6 and (net.is_multicast or (net.is_link_local and r["type"] != RTN_LOCAL)): continue   # the SVI's link-local /128 is kept (self)
            hops = [(r.get_attr("RTA_GATEWAY"), r.get_attr("RTA_OIF"))]
            mp = r.get_attr("RTA_MULTIPATH")
            if mp: hops = [(h.get_attr("RTA_GATEWAY"), h["oif"]) for h in mp]
            self.routes.append((self.vrf_idx[tbl], net, hops, r["type"]))
        self.ipr = ipr

    def underlay_mac(self, ip):
        """MAC of the underlay next hop towards a VTEP (directly connected or via the gateway of its route)"""
        try:
            rt = self.ipr.route("get", dst=ip)[0]; gw = rt.get_attr("RTA_GATEWAY") or ip; oif = rt.get_attr("RTA_OIF")
        except Exception: gw, oif = ip, self.ctl
        n = self.neigh.get((oif, gw))
        return n[0] if n else None

class Mirror:
    def __init__(self, tables, dry=False, verbose=False, mirror_file=None):
        self.tb = tables; self.dry = dry; self.verbose = verbose; self.mirror_file = mirror_file
        self.vtep_idx = {v["ip"]: int(k) for k, v in tables.st["vtep"].items()}
        self.nh_idx = {(v["type"], v["vid"], v["dmac"], v["vtep"], v["vni"]): int(k) for k, v in tables.st["nh"].items()}
        self.probed = {}

    def vtep(self, ip, want):
        if ip not in self.vtep_idx:
            used = set(self.vtep_idx.values()); self.vtep_idx[ip] = next(i for i in range(256) if i not in used)
        want["vtep"][str(self.vtep_idx[ip])] = dict(ip=ip)   # mac filled in later
        return self.vtep_idx[ip]

    def desired(self, k):
        """compute the wanted contents of every table from a kernel snapshot"""
        want = {t: {} for t in ("vlan", "mac", "vni", "vtep", "route", "default", "route6", "default6", "nh", "flood", "sess", "acl", "sa")}
        nh_keys = {}   # next hops used this round; indices stay stable across rounds (table slot 0 = punt)
        def nh(typ, vid=0, dmac=ZERO_MAC, vtep=0, vni=0):
            if typ == "punt": return 0
            key = (typ, vid, dmac, vtep, vni)
            if key not in nh_keys:
                if key not in self.nh_idx:
                    used = set(self.nh_idx.values()); self.nh_idx[key] = next(i for i in range(1, 4096) if i not in used)
                nh_keys[key] = self.nh_idx[key]
            return nh_keys[key]
        for b, d in k.l2.items():
            l3 = 1 if d["svi"] else 0
            want["vlan"][str(d["vid"])] = dict(l3=l3, punt=0, vrf=d["vrf"], l2vni=d["vni"], svi=d["svi"] or "0.0.0.0", flood=None)
            if d["vni"]: want["vni"][str(d["vni"])] = dict(l3=False, vid=d["vid"], vrf=0)
            ips = sorted(k.flood.get(d["vxlan"], set()) - {k.my_ip}, key=ipaddress.ip_address) if d["vxlan"] else []
            if ips: want["flood"][str(d["vid"])] = dict(list=[[ip, self.vtep(ip, want)] for ip in ips])   # VTEP index -> MAC below
        for b, d in k.l3.items():
            want["vni"][str(d["vni"])] = dict(l3=True, vid=0, vrf=d["vrf"])
        for (x, m), ip in k.fdb_remote.items():
            b = k.vxlan_bd[x]
            if b in k.l2: want["mac"][f"{k.l2[b]['vid']}/{m}"] = dict(remote=self.vtep(ip, want), vid=0)
        for (b, m) in k.fdb_local:                       # after the remote ones: a MAC seen locally wins (MAC move)
            if b in k.l2: want["mac"][f"{k.l2[b]['vid']}/{m}"] = dict(remote=None, vid=k.l2[b]["vid"])
        def resolve(vrf, gw, oif):
            """next hop index for a route via gateway gw on interface oif (None = unresolved -> punt)"""
            if gw is None: return 0
            n = k.neigh.get((oif, gw))
            if not n: return None
            dmac = n[0]
            if oif in k.l3:
                d = k.l3[oif]; ip = k.fdb_remote.get((d["vxlan"], dmac))
                if not ip: return None
                return nh("remote", vtep=self.vtep(ip, want), vni=d["vni"], dmac=dmac)
            if oif in k.l2:
                d = k.l2[oif]; ip = k.fdb_remote.get((d["vxlan"], dmac)) if d["vxlan"] else None
                if ip: return nh("remote", vtep=self.vtep(ip, want), vni=d["vni"], dmac=dmac)
                return nh("local", vid=d["vid"], dmac=dmac)
            return 0
        for vrf, net, hops, typ in k.routes:
            v6 = net.version == 6
            if (not v6 and 0 < net.prefixlen < 8) or (v6 and 0 < net.prefixlen < 24): k.warn.append(f"vrf {vrf} {net}: prefix length unsupported, skipped"); continue
            idx = "drop" if typ == RTN_BLACKHOLE else nh("self") if typ == RTN_LOCAL else None   # a sentinel, never a real index
            if idx is None:
                for gw, oif in hops:
                    r = resolve(vrf, gw, oif)
                    if r is not None: idx = r; break
                if idx is None:
                    idx = 0
                    if self.verbose: k.warn.append(f"vrf {vrf} {net}: next hop unresolved -> punt")
            if idx == "drop": idx = nh("drop")
            if net.prefixlen == 0: want["default6" if v6 else "default"][str(vrf)] = dict(nh=idx)
            else: want["route6" if v6 else "route"][f"{vrf}/{net}"] = dict(nh=idx)
        for (oif, ip), (dmac, st) in k.neigh.items():
            if oif not in k.l2: continue
            d = k.l2[oif]; a = ipaddress.ip_address(ip); v6 = a.version == 6
            if v6 and (a.is_link_local or a.ipv4_mapped): continue
            t = "route6" if v6 else "route"; key = f"{d['vrf']}/{ip}/{128 if v6 else 32}"
            if key in want[t] or not (k.addr6.get(oif) if v6 else d["svi"]): continue
            rip = k.fdb_remote.get((d["vxlan"], dmac)) if d["vxlan"] else None
            want[t][key] = dict(nh=nh("remote", vtep=self.vtep(rip, want), vni=d["vni"], dmac=dmac) if rip else nh("local", vid=d["vid"], dmac=dmac))
        for (typ, vid, dmac, vtep, vni), idx in nh_keys.items():
            want["nh"][str(idx)] = dict(type=typ, vid=vid, dmac=dmac, vtep=vtep, vni=vni)
        # mirroring: sessions (target behind an L3VNI, resolved like a route: VRF route -> gateway -> neighbour -> remote VTEP)
        # and rules (--mirror FILE: {"sessions": {"1": {"target": IP, "vrf": NAME, "gre_src": IP}}, "rules": [{"session": 1,
        # "from": "nic"|"fabric"|"any", "vni": N, "ip": 4|6, "src": "a/len", "dst": "a/len", "proto": N, "sport": N, "dport": N}]})
        if self.mirror_file:
            try: mc = json.load(open(self.mirror_file))
            except Exception as e: mc = {}; k.warn.append(f"mirror config {self.mirror_file}: {e}")
            vrf_idx_by_name = {k.name[i]: k.vrf_idx[t] for i, t in k.vrf_table.items() if t in k.vrf_idx}
            for sid, s in mc.get("sessions", {}).items():
                tgt = ipaddress.ip_address(s["target"]); vrfi = vrf_idx_by_name.get(s.get("vrf"))
                if vrfi is None: k.warn.append(f"mirror session {sid}: VRF {s.get('vrf')} unknown"); continue
                gsrc = s.get("gre_src", k.my_ip)
                if ipaddress.ip_address(gsrc).version != tgt.version: k.warn.append(f"mirror session {sid}: gre_src {gsrc} must be IPv{tgt.version} like the target"); continue
                best = None
                for vrf, net, hops, typ in k.routes:
                    if vrf == vrfi and net.version == tgt.version and tgt in net and (best is None or net.prefixlen > best[0].prefixlen): best = (net, hops)
                ent = None
                if best:
                    for gw, oif in best[1]:
                        n = k.neigh.get((oif, gw)) if gw else None
                        if n and oif in k.l3:
                            d = k.l3[oif]; rip = k.fdb_remote.get((d["vxlan"], n[0]))
                            if rip:
                                ent = dict(vtep_ip=rip, vtep_mac=k.underlay_mac(rip) or ZERO_MAC, vni=d["vni"], rmac=n[0], gre_sip=gsrc, gre_dip=str(tgt), sa=s.get("sa")); break
                if ent and ent["sa"] is not None and str(int(ent["sa"])) not in mc.get("sas", {}): k.warn.append(f"mirror session {sid}: SA {ent['sa']} not configured"); ent = None
                if ent: want["sess"][str(int(sid))] = ent
                else: k.warn.append(f"mirror session {sid}: target {tgt} not reachable through an L3VNI -> not mirrored")
            for sid, sa in mc.get("sas", {}).items():                           # ESP SAs: {"key": 64 hex, "salt": N, "spi": N}; spi & 255 == index
                want["sa"][str(int(sid))] = dict(key=sa["key"], salt=int(sa["salt"], 0) if isinstance(sa["salt"], str) else int(sa["salt"]), spi=int(sa["spi"], 0) if isinstance(sa["spi"], str) else int(sa["spi"]), seq=0)
            idx = 0
            for r in mc.get("rules", []):
                action = r.get("action", "mirror")
                if action == "mirror" and str(int(r.get("session", 0))) not in want["sess"]: continue
                if action == "encrypt" and str(int(r.get("sa", 0))) not in want["sa"]: continue
                sides = ["nic", "fabric"] if r.get("from", "any") == "any" and r.get("vni") is not None else [r.get("from", "any")]
                for side in sides:
                    vni = r.get("vni")
                    if vni is not None and side == "nic":                   # the NIC side matches the VLAN id of the VNI
                        vid = next((d["vid"] for d in k.l2.values() if d["vni"] == vni), None)
                        if vid is None: k.warn.append(f"mirror rule: VNI {vni} has no VLAN here"); continue
                        vni = vid
                    want["acl"][str(idx)] = dict(side=side, ver={0: 0, 4: 1, 6: 2}[int(r.get("ip", 0))], src=r.get("src"), dst=r.get("dst"), proto=r.get("proto"),
                                                 sport=r.get("sport"), dport=r.get("dport"), vni=vni, action=action, idx=int(r["sa"] if action == "encrypt" else r["session"])); idx += 1
        self.nh_idx = dict(nh_keys)   # forget unused next hops
        for i, v in want["vtep"].items():
            m = k.underlay_mac(v["ip"])
            if not m:
                k.warn.append(f"VTEP {v['ip']}: underlay next hop unresolved"); m = ZERO_MAC
                if time.time() - self.probed.get(v["ip"], 0) > 5:
                    self.probed[v["ip"]] = time.time(); subprocess.Popen(["ping", "-c", "1", "-W", "1", v["ip"]], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            v["mac"] = m
        self.vtep_idx = {v["ip"]: int(i) for i, v in want["vtep"].items()}   # forget unused VTEPs
        for f in want["flood"].values(): f["list"] = [[ip, want["vtep"][str(i)]["mac"]] for ip, i in f["list"]]
        return want

    def apply(self, want):
        """write the difference between the state file and the wanted state; returns number of changes"""
        cur = self.tb.st; n = 0
        def same(a, b): return {x: y for x, y in a.items() if x not in ("slot", "slots", "start", "n", "flood")} == {x: y for x, y in b.items() if x != "flood"}
        def chg(t, key, v, delete=False):
            nonlocal n; n += 1
            log(f"  {'-' if delete else '+'} {t} {key} {'' if delete else v}")
            if self.dry: return
            tb = self.tb
            if t == "vtep": tb.vtep(int(key), v.get("ip", "0.0.0.0"), v.get("mac", ZERO_MAC), delete=delete)
            elif t == "nh": tb.nh(int(key), v.get("type", "punt"), v.get("vid", 0), v.get("dmac", ZERO_MAC), v.get("vtep", 0), v.get("vni", 0), delete=delete)
            elif t == "vlan": tb.vlan(int(key), 0 if delete else 1, v.get("l3", 0), v.get("punt", 0), v.get("vrf", 0), v.get("l2vni", 0), v.get("svi", "0.0.0.0"), None)
            elif t == "flood": tb.flood(int(key), [] if delete else [tuple(e) for e in v["list"]], delete=delete)
            elif t == "vni": tb.vni(int(key), v.get("l3", False), v.get("vid", 0), v.get("vrf", 0), delete=delete)
            elif t == "mac":
                bd, mac = key.split("/"); tb.mac(int(bd), mac, v.get("remote"), v.get("vid", 0), delete=delete)
            elif t == "route":
                vrf, pfx = key.split("/", 1); tb.route(int(vrf), pfx, v.get("nh", 0), delete=delete)
            elif t == "default": tb.default(int(key), v.get("nh", 0), delete=delete)
            elif t == "route6":
                vrf, pfx = key.split("/", 1); tb.route6(int(vrf), pfx, v.get("nh", 0), delete=delete)
            elif t == "default6": tb.default6(int(key), v.get("nh", 0), delete=delete)
            elif t == "sess": tb.session(int(key), **({} if delete else v), delete=delete)
            elif t == "acl": tb.acl(int(key), **({} if delete else v), delete=delete)
            elif t == "sa": tb.sa(int(key), **({} if delete else v), delete=delete)
        # deletes first (routes before next hops, MACs before VTEPs, rules before sessions), then adds (VTEPs, next hops, sessions before their users)
        for t in ("acl", "sess", "sa", "route", "default", "route6", "default6", "mac", "vni", "flood", "vlan", "nh", "vtep"):
            for key in list(cur[t]):
                if key not in want[t]: chg(t, key, cur[t][key], delete=True)
        for t in ("vtep", "nh", "flood", "vlan", "vni", "mac", "route", "default", "route6", "default6", "sa", "sess", "acl"):
            for key, v in want[t].items():
                if key not in cur[t] or not same(cur[t][key], v):
                    try: chg(t, key, v)
                    except SystemExit as e: log(f"  ! {t} {key}: {e}")
        return n

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--my-ip", dest="myip", help="local VTEP IP (default: 'local' of the vxlan devices)")
    ap.add_argument("--ctl-vid", dest="ctlvid", type=int, help="control VLAN (default: VLAN id of the interface carrying the VTEP IP)")
    ap.add_argument("--once", action="store_true", help="sync once and exit"); ap.add_argument("--dry-run", action="store_true", dest="dry", help="print, do not write")
    ap.add_argument("--no-clear", action="store_true", dest="noclear", help="trust the state file instead of clearing the tables at start")
    ap.add_argument("--interval", type=float, default=10.0, help="periodic resync (s)"); ap.add_argument("-v", action="store_true", dest="verbose")
    ap.add_argument("--refresh", type=float, default=30.0, help="activity poll: refresh kernel FDB entries / neighbours seen by the card (s, 0 = off)")
    ap.add_argument("--learn-poll", type=float, default=0.5, dest="lpoll", help="learn FIFO poll interval (s, 0 = off)")
    ap.add_argument("--resp", type=int, choices=(0, 1), default=1, help="ARP/ND responder for the anycast gateway in the card (default on)")
    ap.add_argument("--punt-limit", type=int, default=50000, dest="plim", metavar="PPS", help="punt rate limit per side, frames/s (0 = off)")
    ap.add_argument("--mirror", metavar="FILE", dest="mirror", help="mirror sessions and rules (JSON, re-read on every sync; see Mirror.desired)")
    a = ap.parse_args()
    b = bitw.t.Bar0(bitw.t.find_device())
    if b.rd(0x40) != bitw.SYSID: sys.exit(f"sysid 0x{b.rd(0x40):08x}: not the bitw bitstream")
    tb = bitw.Tables(b)
    if not a.noclear and not a.dry: tb.clear(); log("tables cleared")
    # events: a plain non-blocking rtnetlink socket subscribed to link/neigh/addr/route groups is only the trigger (its
    # content is never parsed); pyroute2's bound socket blocked for minutes in get() after select() had reported it readable
    ev = socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, 0); ev.bind((0, 0x1 | 0x4 | 0x10 | 0x40 | 0x100 | 0x400)); ev.setblocking(False)
    ipr = IPRoute()                                           # dumps only
    mir = Mirror(tb, a.dry, a.verbose, a.mirror); first = True; next_learn = next_refresh = time.time() + 1.0
    while True:
        k = Kernel(ipr, a.myip, a.ctlvid, a.verbose)
        if first:
            if not a.dry:
                tb.load({"gw_mac": k.gw_mac, "my_ip": k.my_ip, "ctl": [k.ctl_vid, 0], "punt": 1, "fwd": 1, "resp": a.resp, "punt_limit": a.plim, "mirror": 1 if a.mirror else 0, "crypto": 1 if a.mirror else 0}, b)
            log(f"gateway MAC {k.gw_mac}  VTEP IP {k.my_ip}  control VLAN {k.ctl_vid} on {k.name[k.ctl]}  VRFs {k.vrf_idx}  "
                f"L2 BDs {[(k.name[b], d['vid'], d['vni']) for b, d in k.l2.items()]}  L3VNIs {[(k.name[b], d['vni'], d['vrf']) for b, d in k.l3.items()]}")
            first = False
        want = mir.desired(k)
        n = mir.apply(want)
        for w in k.warn: log("  !", w)
        if n: log(f"{n} change(s)")
        if a.once: break
        # wait for netlink events (debounce 0.2 s), periodic resync; poll the learn FIFO and the activity bitmaps meanwhile
        deadline = time.time() + a.interval; quiet_at = None
        while True:
            now = time.time(); waits = [deadline] + ([quiet_at] if quiet_at is not None else [])
            if a.lpoll and not a.dry: waits.append(next_learn)
            if a.refresh and not a.dry: waits.append(next_refresh)
            r, _, _ = select.select([ev], [], [], max(0.0, min(waits) - now))
            if r:
                while True:
                    try: ev.recv(65536)
                    except (BlockingIOError, InterruptedError): break
                    except OSError: break                     # ENOBUFS after a burst: the resync below covers it
                quiet_at = time.time() + 0.2; continue
            now = time.time()
            if a.lpoll and not a.dry and now >= next_learn:
                next_learn = now + a.lpoll
                for vid, mac in tb.learn():
                    bd = next((d for d in k.l2.values() if d["vid"] == vid), None)
                    if bd: log(f"  learn {vid}/{mac} -> fdb on {k.name[bd['port']]}"); sh("bridge", "fdb", "replace", mac, "dev", k.name[bd["port"]], "master", "dynamic")
            if a.refresh and not a.dry and now >= next_refresh:
                next_refresh = now + a.refresh; t0 = now
                macs, rts = tb.activity()
                for key in macs:
                    vid, mac = key.split("/"); bd = next((d for d in k.l2.values() if d["vid"] == int(vid)), None)
                    if bd: sh("bridge", "fdb", "replace", mac, "dev", k.name[bd["port"]], "master", "dynamic")
                for key in rts:
                    nh = tb.st["nh"].get(str((tb.st["route6"] if ":" in key else tb.st["route"])[key]["nh"]), {})
                    bd = next((b for b, d in k.l2.items() if d["vid"] == nh.get("vid")), None)
                    if nh.get("type") == "local" and bd: sh("ip", "neigh", "replace", key.split("/")[1], "lladdr", nh["dmac"], "dev", k.name[bd], "nud", "reachable")
                if a.verbose: log(f"  active: {len(macs)} MAC(s), {len(rts)} neighbour(s) refreshed ({time.time() - t0:.2f} s)")
            if (quiet_at is not None and now >= quiet_at) or now >= deadline: break

if __name__ == "__main__":
    main()
