# bitw: packet-flow architecture

Rough block views of the `bitw` bitstream, one per feature. Everything is a 256-bit-per-cycle word stream (`valid, sop,
eop, err, lb (bytes in the last word), data`); where a stream carries a per-frame *descriptor* it is written next to the
stream. The NIC side runs on the recovered clocks of the 4 x 12.89 Gb/s lanes to the ConnectX-4 Lx (201 MHz), the fabric
side on the 4 x 10.3125 Gb/s QSFP lanes (161 MHz). Store-and-forward FIFOs cross between them.

The source files are the detailed reference: every file starts with a header that places it in the data path and
states the stream conventions, and every module header describes its pipeline stages, latencies, back-pressure, the
table and descriptor layouts it depends on (with bit positions) and its counters. Start with `bitw.v` (top level,
register bits), then `fwd.v` (descriptor and table layouts), `edit.v` (what each action does to a frame), `mac40.v`
(MAC layer and the frame FIFOs) and `gcm.v` (ESP engines).

## 1. The two sides

```mermaid
flowchart LR
  subgraph NIC["NIC side (host NIC, 50G, 201 MHz)"]
    nrx[pcs_rx + align] --> nmac[rx_mac<br/>FCS check, PAUSE terminate] --> nfwd[fwd N<br/>lookups, descriptor]
    nfwd -- "x: to fabric" --> ffN[(fw_fifo x)]
    nfwd -- "h: hairpin" --> fh[(fw_fifo h)]
    nfwd -- "m: mirror copy" --> fmN[(fw_fifo m)]
    arbN[fw_arb] --> editN[frame_edit N] --> ntx[tx_mac + pcs_tx]
  end
  subgraph FAB["fabric side (QSFP, 40G, 161 MHz)"]
    qrx[pcs_rx + align] --> qmac[rx_mac] --> grx[gcm_rx<br/>ESP decrypt] --> qfwd[fwd Q]
    qfwd -- "x: to NIC" --> ffQ[(fw_fifo x)]
    qfwd -- "m: mirror copy" --> fmQ[(fw_fifo m)]
    repl[fw_repl<br/>BUM replication] --> arbQ[fw_arb] --> editQ[frame_edit Q] --> gtx[gcm_tx<br/>ESP encrypt] --> qtx[tx_mac + pcs_tx]
  end
  ffN --> repl
  fmN --> arbQ
  fmQ --> arbQ
  ffQ --> arbN
  fh --> arbN
  host[host: PCIe BAR0<br/>tables, counters, evpnd] -.-> nfwd & qfwd & editQ & grx & gtx
```

* `fwd` decides, `frame_edit` rewrites: the forwarding engine never touches bytes, it emits a descriptor
  `{len, dcp, rmac, rip, dmac, vni, pcp, vid, act}` (plus a flood-list index and a replicate flag) per frame per
  destination; the editor on the transmit side applies the action.
* `fw_fifo` admits whole frames only (512 words free at sop) and hands a frame to the reader only when its last word is
  in, so the streaming `tx_mac` never underruns. The FIFOs are held in reset until the receive side is aligned. The
  frame's descriptor travels in a second (token) FIFO written with the last word; the reader waits four cycles after a
  token becomes visible before starting its frame, so the data words written before it are visible too, and the token
  output is registered once on the way to the editor (the token is stable until its pop, so the cycle is free). Both
  are plain show-ahead `dcfifo`s: show-ahead with `add_ram_output_register` misbehaved on hardware (frames were edited
  with another frame's descriptor) although no simulation model shows a difference.
* Frames with `err` (bad FCS on receive, failed ICV on decrypt) are transmitted with an inverted FCS so the far MAC
  drops them; nothing is silently rewritten.

## 2. Lookup pipeline (fwd, 19 stages, one frame launch per frame)

```mermaid
flowchart LR
  P0[launch: words 0..3<br/>parse outer/inner headers] --> VNI[VNI table<br/>2 ways] --> VLAN[VLAN table<br/>vrf, l2vni, svi, flood list]
  VLAN --> MAC[MAC table<br/>2 ways, per bridge domain] & RT4[IPv4 routes<br/>25 tables, one per prefix length] & RT6[IPv6 routes<br/>16 tables] & SRC[source MAC / IP<br/>activity, learn]
  RT4 & RT6 --> LPM[longest match] --> NH[next-hop table<br/>local / remote / punt / drop / self] --> VTEP[VTEP table<br/>IP, underlay MAC]
  MAC --> VTEP
  P0 --> ACL[mirror / encrypt ACL<br/>16 value-mask rules]
  VTEP & ACL --> DEC["decision -> descriptors x / h / m"] --> RF[(result FIFO)]
  P0 -. "frame words, 31-cycle delay line" .-> OUT[output: words + descriptors]
  RF --> OUT
```

Keys are hashed (CRC32) into direct-indexed RAMs with a compare on the stored key; all tables are written by the host
through one table-write window (`twaddr/twd*/twgo`) into both sides' copies.

## 3. VXLAN EVPN forwarding

```mermaid
flowchart LR
  subgraph from_workload["workload -> fabric (NIC side)"]
    w1[VLAN tag V from the workload] --> l2{dst MAC?}
    l2 -- "remote MAC (type-2)" --> enc[act 5: strip tag,<br/>VXLAN encap to its VTEP, L2VNI]
    l2 -- "gateway MAC + IP" --> rt{route in the VLAN's VRF}
    rt -- "next hop local" --> r7["act 7: MAC rewrite, TTL-1,<br/>checksum, tag of the target VLAN -> hairpin"]
    rt -- "next hop remote" --> r8["act 8: MAC rewrite -> encap<br/>into the L3VNI, dst = router MAC"]
    rt -- "SVI itself / unresolved" --> punt
    l2 -- "local MAC" --> hp[act 0: hairpin back to the NIC]
    l2 -- "broadcast / unknown" --> bum[flood: act 5 with the<br/>replicate flag + punt copy]
  end
  subgraph from_fabric["fabric -> workload (fabric side)"]
    f1[VXLAN to my VTEP IP] --> vni{VNI?}
    vni -- "L2VNI" --> d6[act 6: decap, push the VLAN tag]
    vni -- "L2VNI, inner dst = gateway" --> d7[act 7 on the inner frame<br/>decap + route locally]
    vni -- "L3VNI" --> d7
    vni -- "L3VNI, next hop remote / miss" --> rawpunt[act 3: raw punt]
    f1x[not VXLAN to me: ARP, BGP, ICMP, LLDP ...] --> rawpunt
  end
```

The kernel's view (bridges, FDB, neighbours, VRF routes) is mirrored into the tables by `evpnd`; FRR runs behind the
control VLAN.

## 4. Punt and inject (control plane path)

```mermaid
flowchart LR
  wl[workload frame for the gateway<br/>ARP, BGP, ICMP to the SVI ...] --> fwdN[fwd N: act 3 push control tag 4000] --> hp[(hairpin FIFO)] --> editN[frame_edit N] --> nic[host NIC]
  nic2[host: frame on VLAN 4000] --> fwdN2[fwd N: act 4 pop control tag] -->|inner tag: workload VLAN| hp
  fwdN2 -->|no inner tag: underlay| ffN[(fw_fifo x)] --> fab[fabric]
  fab2[fabric: non-VXLAN or raw punt] --> fwdQ[fwd Q: act 3] --> ffQ[(fw_fifo x)] --> editN
  lim[token bucket per side<br/>punt rate limit] -.-> fwdN & fwdQ
  vf["SR-IOV control VF<br/>e-switch: VLAN 4000 <-> VF"] -.-> nic
```

The host side of the control VLAN is a VF of the ConnectX-4 Lx in switchdev mode (`sriov.sh`); the PF carries the
workload VLANs.

## 5. BUM ingress replication

```mermaid
flowchart LR
  bc[broadcast / multicast / unknown unicast<br/>from a workload] --> fwdN[fwd N: act 5, replicate flag,<br/>flood-list index from the VLAN entry] --> ffN[(fw_fifo x)]
  ffN --> repl[fw_repl: store the frame,<br/>replay once per list entry]
  fl[(flood list table<br/>VTEP IP + MAC runs)] --> repl
  repl -->|copy 1..n, rip/rmac patched| edit[frame_edit Q: encap] --> fab[fabric]
  fwdN -->|punt copy| hp[(hairpin FIFO)] --> host[host bridge: learning<br/>ports isolated, no re-flood]
```

`evpnd` turns the vxlan device's type-3 entries (all-zero FDB entries with a VTEP destination) into the flood lists.

## 6. ARP / ND responder for the anycast gateway

```mermaid
flowchart LR
  req["ARP request for the SVI IPv4<br/>or NS for an address with a 'self' route"] --> fwdN["fwd N: target looked up<br/>instead of the destination; act 10"] --> hp[(hairpin FIFO)]
  hp --> edit[frame_edit N: build the reply<br/>ARP reply / NA with checksum] --> wl[workload]
```

Nothing is punted or flooded for an answered request; DAD solicitations (source ::) are left alone.

## 7. Port mirroring (GRE over the mirror L3VNI)

```mermaid
flowchart LR
  any[frame on either side] --> acl["ACL hit, action mirror:<br/>session s"] --> m[(mirror FIFO of that side)]
  m --> arbQ[fw_arb Q, behind the main traffic] --> edit[frame_edit Q act 11]
  sess[("session table<br/>VTEP, L3VNI, router MAC,<br/>GRE src/dst v4 or v6, optional SA")] --> edit
  edit --> out["VXLAN(mirror L3VNI) + Eth(router MAC)<br/>+ IPv4 or IPv6 + [ESP] + GRE 0x6558 + frame"] --> fab[fabric] --> col["collector: gretap / ip6gretap<br/>(xfrm decrypt if ESP)"]
```

The mirrored copy is the frame as received (the inner frame for VXLAN arrivals); the main copy is unaffected. `evpnd`
resolves a session's target like a route (VRF route, neighbour, remote VTEP through an L3VNI).

## 8. ESP (AES-256-GCM) inside an L3VNI

```mermaid
flowchart LR
  subgraph enc["encrypt (fabric transmit)"]
    e1[act 8 with the encrypt flag<br/>from an ACL rule, SA n] --> edit[frame_edit Q: insert ESP header + IV<br/>after the inner IP header, protocol 50,<br/>sequence number per SA] --> cmd[command: SA, payload offset,<br/>length, next header, seq, SPI, salt]
    cmd --> gtx[gcm_tx]
    subgraph gtx_in["gcm_tx"]
      c[C: shift to 16-byte lanes,<br/>trailer] --> d1[D1 delay] --> E[E: xor keystream,<br/>GHASH blocks] --> d2[D2 delay] --> R[R: wait for the tag,<br/>insert ICV] --> H[H: shift back] --> of[(output FIFO,<br/>store-and-forward)]
      aes[2 x AES-256 pipelines<br/>counter blocks] --> E
      gh[GHASH: 8 GF multipliers,<br/>key powers H^1..H^8 per SA] --> R
    end
    of --> txm[tx_mac]
  end
  subgraph dec["decrypt (fabric receive)"]
    rxm[rx_mac] --> grx[gcm_rx: parse VXLAN + inner IP + ESP,<br/>SA by SPI, decrypt, strip ICV,<br/>verdict with the last word] --> fwdQ[fwd Q: act 6/7/9 with pop fields] --> editN[frame_edit N: remove ESP header<br/>and trailer, restore protocol] --> wl[workload]
    grx -- "bad ICV" --> err["err flag -> dropped at the transmitter"]
  end
  sa[(SA table: 15 round keys,<br/>salt/SPI/seq, H^1..H^8)] -.-> gtx & grx
```

Keys are expanded on the host (`aesgcm.py`, which also computes the key powers H^1..H^8); the sequence number advances
in the editor per encrypted frame. GHASH works from a block FIFO (8 banks, up to 4 writes and 8 reads per cycle) and
issues a group of up to eight blocks to eight pipelined GF(2^128) multipliers; block j of a group of m multiplies H^(m-j)
and block 0 also carries the running hash, so the next group can be issued in the cycle the products arrive. The
multipliers' latency of four cycles therefore sets the pace at eight blocks per four cycles, the two 128-bit lanes of a
word per cycle: line rate. A group ends early at the block flagged last (the length block), so a frame never waits for
the next one. (The first version issued groups of four, one block per cycle, about half of line rate.)

* The decrypt engine never stalls the receive MAC: an elastic buffer absorbs the words while the pipeline is held, and a
  word that finds it full drops the rest of its frame (counted). The buffer releases a frame only once its first four
  words (or its end) are in, so those words leave back to back and the header parse, launched by word 3, is always
  complete when the first word reaches the editing stage; the idle cycles the 40G MAC leaves inside frames otherwise
  race the fixed-length delay line.
* Both engines hold at most six ESP frames whose GHASH is still pending (the per-frame rings have eight entries); the
  pipeline enable, a register that acts one cycle late with a one-word skid, also stops on a nearly full GHASH block FIFO
  or output FIFO. The GHASH drains without the enable, so the guard cannot deadlock.
* The encrypt engine's output FIFO counts a frame as complete only when its last word is readable (two cycles after the
  write, like the data), not when it is written: released at the write, a reader standing at the frame's head could run
  dry inside the frame when an enable bubble had separated the last words from the rest, and the transmit MAC cannot
  pause inside a frame. (The 8-block GHASH exposed this in simulation; the earlier scheduler hid it most of the time.)
* Everything that moves with the pipeline enable is clocked by it, including the read side of the per-stage round-key
  RAMs in the AES pipelines (a RAM that keeps following its address while the stages stand still hands the next stage the
  key of the block behind after a stall). Frame constants switch exactly with the first word at the lane stage, because
  the next frame's first word may already be in the stage before while the current frame's trailer words are generated.
* FIFO entries become readable two cycles after their write: the look-ahead read of the entry behind the head may fall
  into the cycle of its write, and a same-address read-during-write is undefined in the RAM block. The simulation model
  returns X in that case (`-DRWCHECK`, the default in `sim/run.sh`).
* Fragmented ESP cannot be decrypted inline (the ICV is in the last fragment): the peer's MTU or the TCP MSS must leave
  room for the ESP overhead.

## 9. Feedback to the control plane

```mermaid
flowchart LR
  src[every workload frame: source MAC + IP looked up] --> act[activity bitmaps<br/>MAC slots, /32 and /128 slots] --> host[evpnd: refresh FDB entries<br/>and neighbours the hardware keeps busy]
  src --> learn[learn FIFO: unknown or<br/>moved source MACs] --> host2["evpnd: dynamic FDB entries<br/>-> FRR advertises type-2"]
  cnt[per-stage counters, PAUSE, FIFO levels] --> tool[bitw.py status]
```

## 10. Flow control

```mermaid
flowchart LR
  far[fabric partner sends PAUSE] --> qmac[rx_mac Q terminates it] --> qtx[tx_mac Q stalls frame starts]
  qtx -.-> ffN[("fw_fifo N->Q fills")]
  ffN -- "level above threshold" --> ntx[tx_mac N sends PAUSE to the host NIC]
  ntx --> nic["host NIC throttles<br/>(ethtool -a: rx on)"]
```
