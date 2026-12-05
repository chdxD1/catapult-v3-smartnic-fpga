#!/usr/bin/env bash
# VXLAN EVPN data-plane test with the bitw bitstream. Topology on this host (PC with the card):
#   NIC side (ConnectX-4 Lx PF $NIC, carries the workload VLANs and the control VLAN 4000):
#     ns wl   v100 192.168.81.10/24  MAC 02:00:00:00:01:10  gw 192.168.81.1   (workload in VLAN 100 / L2VNI 10100)
#     ns wl2  v200 192.168.82.20/24  MAC 02:00:00:00:02:20  gw 192.168.82.1   (workload in VLAN 200 / L2VNI 10200)
#     ns gw   ctl (VLAN 4000, MAC = anycast gateway MAC 02:ca:7a:00:00:10) 192.168.90.1/24 = underlay/VTEP address,
#             ctl.100 192.168.81.1/24 and ctl.200 192.168.82.1/24 = anycast gateway SVIs (stand-in for FRR + kernel)
#   fabric side (ConnectX-3 in ns far = the remote VTEP / underlay neighbour):
#     $CX3 192.168.90.2/24; vx100 = VXLAN 10100 to 192.168.90.1, 192.168.81.2/24 (L2 stretch of VLAN 100)
#     vx20001 = L3VNI 20001, 10.5.5.5/8, routes 192.168.82.0/24 via the gateway MAC into the L3VNI (symmetric IRB)
# Card: VRF 1 with VLAN 100/200, routes /32 for the workloads (local next hops) and 10/8 into the L3VNI, default -> punt.
# Usage: tools/evpn_test.sh setup|ping|iperf|status|clean
set -euo pipefail
cd "$(dirname "$0")"
NIC=${NIC:-enp1s0np0}; FAR=far
detect_cx3() { local d n drv; for d in /sys/class/net/*; do n=${d##*/}; case $n in *d1) continue;; esac; drv=$(readlink -f "$d/device/driver" 2>/dev/null || true); [ "${drv##*/}" = mlx4_core ] && { echo "$n"; return 0; }; done; return 0; }
CX3=${CX3:-$(detect_cx3)}
[ -n "$CX3" ] || CX3=$(sudo ip netns exec $FAR sh -c 'for d in /sys/class/net/*; do n=${d##*/}; case $n in *d1) continue;; esac; drv=$(readlink -f "$d/device/driver" 2>/dev/null || true); [ "${drv##*/}" = mlx4_core ] && { echo "$n"; break; }; done' 2>/dev/null || true)
[ -n "$CX3" ] || { echo "no ConnectX-3 port found (set CX3=...)" >&2; exit 1; }
B=./bitw.py
GWMAC=02:ca:7a:00:00:10; WL1MAC=02:00:00:00:01:10; WL2MAC=02:00:00:00:02:20; VXMAC=02:00:00:00:0f:dd
ns() { sudo ip netns exec "$@"; }
clean() {
  for n in wl wl2 gw; do sudo ip netns del $n 2>/dev/null || true; done
  for v in v100 v200 ctl; do sudo ip link del $v 2>/dev/null || true; done
  if ip netns list | grep -q "^$FAR"; then
    for v in vx100 vx20001 f100 f200; do ns $FAR ip link del $v 2>/dev/null || true; done
    ns $FAR ip addr flush dev $CX3 2>/dev/null || true
  else
    sudo ip netns add $FAR; sudo ip link set $CX3 netns $FAR
  fi
  sudo ip addr flush dev $NIC; sudo ip link set $NIC mtu 1504; sudo ip link set $NIC up
  sudo $B --fwd 0 --punt 0 >/dev/null
}
setup() {
  clean
  ns $FAR ip link set lo up; ns $FAR ip link set $CX3 mtu 1600 up; ns $FAR ip addr add 192.168.90.2/24 dev $CX3
  CX3MAC=$(ns $FAR cat /sys/class/net/$CX3/address)
  # far: L2VNI 10100 and L3VNI 20001 devices
  ns $FAR ip link add vx100 type vxlan id 10100 local 192.168.90.2 remote 192.168.90.1 dstport 4789 dev $CX3
  ns $FAR ip link set vx100 address 02:00:00:00:0f:02 mtu 1500 up; ns $FAR ip addr add 192.168.81.2/24 dev vx100
  ns $FAR ip link add vx20001 type vxlan id 20001 local 192.168.90.2 remote 192.168.90.1 dstport 4789 dev $CX3
  ns $FAR ip link set vx20001 address $VXMAC mtu 1500 up; ns $FAR ip addr add 10.5.5.5/8 dev vx20001
  ns $FAR ip neigh replace 10.0.0.1 lladdr $GWMAC dev vx20001 nud permanent
  ns $FAR ip route replace 192.168.82.0/24 via 10.0.0.1 dev vx20001 onlink
  ns $FAR sysctl -qw net.ipv4.ip_forward=0
  # gateway namespace behind the control VLAN
  sudo ip netns add gw
  sudo ip link add link $NIC name ctl type vlan id 4000; sudo ip link set ctl netns gw
  ns gw ip link set lo up; ns gw ip link set ctl address $GWMAC mtu 1500 up; ns gw ip addr add 192.168.90.1/24 dev ctl
  for v in 100:81 200:82; do vid=${v%:*}; net=${v#*:}; ns gw ip link add link ctl name ctl.$vid type vlan id $vid; ns gw ip link set ctl.$vid up; ns gw ip addr add 192.168.$net.1/24 dev ctl.$vid; done
  # workloads
  for w in wl:100:81:10:$WL1MAC wl2:200:82:20:$WL2MAC; do
    IFS=: read -r n vid net host mac <<<"$w"
    sudo ip netns add $n; sudo ip link add link $NIC name v$vid type vlan id $vid; sudo ip link set v$vid netns $n
    ns $n ip link set lo up; ns $n ip link set v$vid address $mac mtu 1500 up; ns $n ip addr add 192.168.$net.$host/24 dev v$vid; ns $n ip route add default via 192.168.$net.1
  done
  cat > /tmp/evpn_topo.json <<JSON
{"gw_mac": "$GWMAC", "my_ip": "192.168.90.1", "ctl": [4000, 0],
 "vteps": [{"idx": 0, "ip": "192.168.90.2", "mac": "$CX3MAC"}],
 "vlans": [{"vid": 100, "l3": 1, "vrf": 1, "l2vni": 10100, "svi": "192.168.81.1", "flood": 0},
           {"vid": 200, "l3": 1, "vrf": 1, "l2vni": 10200, "svi": "192.168.82.1", "flood": 0}],
 "vnis": [{"vni": 10100, "vid": 100}, {"vni": 10200, "vid": 200}, {"vni": 20001, "l3": true, "vrf": 1}],
 "nhs": [{"idx": 0, "type": "punt"}, {"idx": 1, "type": "local", "vid": 100, "dmac": "$WL1MAC"}, {"idx": 2, "type": "local", "vid": 200, "dmac": "$WL2MAC"},
         {"idx": 3, "type": "remote", "vtep": 0, "vni": 20001, "dmac": "$VXMAC"}],
 "routes": [{"vrf": 1, "prefix": "192.168.81.10/32", "nh": 1}, {"vrf": 1, "prefix": "192.168.82.20/32", "nh": 2}, {"vrf": 1, "prefix": "10.0.0.0/8", "nh": 3}, {"vrf": 1, "prefix": "0.0.0.0/0", "nh": 0}],
 "macs": [{"bd": 100, "mac": "$WL1MAC", "vid": 100}, {"bd": 200, "mac": "$WL2MAC", "vid": 200}, {"bd": 100, "mac": "02:00:00:00:0f:02", "remote": 0}],
 "punt": 1, "fwd": 1}
JSON
  sudo $B --tables-clear >/dev/null; sudo $B --load /tmp/evpn_topo.json; sudo $B --side n --clear >/dev/null; sudo $B --side q --clear >/dev/null
  sleep 1
}
p() { local n=$1 dst=$2 what=$3; if ns $n ping -c 4 -i 0.2 -W 1 $dst >/dev/null 2>&1; then echo "OK    $what ($n -> $dst)"; else echo "FAIL  $what ($n -> $dst)"; fi; }
pings() {
  p wl  192.168.81.1  "workload -> anycast gateway SVI (punt + inject)"
  p gw  192.168.90.2  "gateway underlay -> far (inject to fabric, raw punt back)"
  p wl  192.168.81.2  "L2VNI 10100 stretch: workload -> far vx100 (encap/decap, flood for ARP)"
  p wl  192.168.82.20 "routing between local VLANs on the card (hairpin, act 7)"
  p wl2 192.168.81.10 "routing between local VLANs, other direction"
  p wl  10.5.5.5      "routing into the L3VNI (act 8) / return via L2VNI"
  p wl2 10.5.5.5      "symmetric IRB: into the L3VNI and back from the L3VNI (act 7 on a decapsulated frame)"
  p far 192.168.82.20 "far -> workload through the L3VNI"
}
iperf() {
  for t in "wl 192.168.81.2 far L2VNI" "wl 192.168.82.20 wl2 routed-hairpin" "wl2 10.5.5.5 far L3VNI" "far 192.168.82.20 wl2 L3VNI-inbound"; do
    set -- $t; (ns $3 iperf3 -s -1 >/dev/null 2>&1 &); sleep 1
    echo "--- TCP $4: $1 -> $2"; ns $1 iperf3 -c $2 -t 4 2>&1 | grep -E "receiver" || echo "iperf failed"
    (ns $3 iperf3 -s -1 >/dev/null 2>&1 &); sleep 1
    echo "--- UDP $4: $1 -> $2"; ns $1 iperf3 -c $2 -u -b 0 -l 1400 -t 4 2>&1 | grep -E "receiver" || echo "iperf failed"
  done
}
case "${1:-}" in
  setup) setup ;;
  ping) pings ;;
  iperf) iperf ;;
  status) sudo $B | grep -E "^side|^gateway|fwd:|editor|rx_mac|fifo \(" | cut -c1-170; ns far ip -s link show vx100 | tail -4 ;;
  clean) clean ;;
  all) setup; pings; iperf; sudo $B | grep -E "^side|^gateway|fwd:|editor|rx_mac|fifo \(" | cut -c1-170 ;;
  *) echo "usage: $0 setup|ping|iperf|status|clean|all" ;;
esac
