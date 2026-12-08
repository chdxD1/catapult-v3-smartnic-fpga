#!/usr/bin/env bash
# VXLAN EVPN with a real control plane: FRR (BGP EVPN) in the gateway namespace, tools/evpnd.py mirroring the kernel
# state into the card. Topology on this host (PC with the card):
#   NIC side (ConnectX-4 Lx PF $NIC: workload VLANs + control VLAN 4000; after tools/sriov.sh setup the control VLAN is
#   steered to the SR-IOV VF $VFNAME with the tag popped, and that VF becomes ctl inside ns gw instead of a PF sub-device):
#     ns gw   leaf control plane behind the control VLAN: ctl (VLAN 4000, MAC = anycast gateway MAC) 192.168.90.1 = VTEP;
#             per L2VNI a VLAN-unaware bridge brV = {ctl.V, vxlanV} in vrf1 with the anycast gateway SVI IP;
#             br20001 = {vxlan20001} in vrf1 = L3VNI (own MAC = router MAC). FRR 'gw' (AS 65001): EVPN to far, IPv4 to the workload wl.
#     ns wl   v100 192.168.81.10/24 MAC 02:00:00:00:01:10, FRR 'wl' (AS 65010) advertises 10.77.0.0/24 and 2001:db8:77::/64 to the gateway
#   IPv6 everywhere in parallel: SVIs 2001:db8:81::1 / 2001:db8:82::1 (anycast on both leaves), hosts ::10 ::20 ::2, far lo5 2001:db8:5::5/48
#     ns wl2  v200 192.168.82.20/24 MAC 02:00:00:00:02:20 (plain host)
#   fabric side (ConnectX-3 in ns far = remote leaf, Linux software VXLAN):
#     $CX3 192.168.90.2/24; brf100 = {vx100 (VNI 10100), veth to ns fh} with the same anycast gateway 192.168.81.1 / MAC;
#     brf20001 = {vx20001 (VNI 20001)}; both in vrfF; lo5 10.5.5.5/8. FRR 'far' (AS 65002).
#     ns fh   host behind far: 192.168.81.2/24 MAC 02:00:00:00:0f:02
# Usage: tools/evpn_frr.sh setup|ping|iperf|status|bgp|log|clean|all
set -euo pipefail
cd "$(dirname "$0")"
NIC=${NIC:-enp1s0np0}; FAR=far; HERE=$(pwd); VFNAME=${VFNAME:-ctlvf}
detect_cx3() { local d n drv; for d in /sys/class/net/*; do n=${d##*/}; case $n in *d1) continue;; esac; drv=$(readlink -f "$d/device/driver" 2>/dev/null || true); [ "${drv##*/}" = mlx4_core ] && { echo "$n"; return 0; }; done; return 0; }
CX3=${CX3:-$(detect_cx3)}
[ -n "$CX3" ] || CX3=$(sudo ip netns exec $FAR sh -c 'for d in /sys/class/net/*; do n=${d##*/}; case $n in *d1) continue;; esac; drv=$(readlink -f "$d/device/driver" 2>/dev/null || true); [ "${drv##*/}" = mlx4_core ] && { echo "$n"; break; }; done' 2>/dev/null || true)
[ -n "$CX3" ] || { echo "no ConnectX-3 port found (set CX3=...)" >&2; exit 1; }
B=./bitw.py
ESPKEY=000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f; ESPSALT=a1b2c3d4; ESPKEY3=3333333333333333333333333333333333333333333333333333333333333333; ESPSALT3=0303c3d3; ESPKEY2=1f1e1d1c1b1a19181716151413121110ffeeddccbbaa99887766554433221100; ESPSALT2=55667788
GWMAC=02:ca:7a:00:00:10; RTMAC=02:ca:7a:00:00:11; WL1MAC=02:00:00:00:01:10; WL2MAC=02:00:00:00:02:20; FHMAC=02:00:00:00:0f:02
ns() { sudo ip netns exec "$@"; }
# namespace teardown is asynchronous: a VLAN id can still be taken by a device in a dying namespace for a moment
mkvlan() { local i; for i in $(seq 20); do sudo ip link add link "$1" name "$2" type vlan id "$3" 2>/dev/null && return 0; sleep 0.3; done; sudo ip link add link "$1" name "$2" type vlan id "$3"; }
clean() {
  sudo systemctl stop evpnd 2>/dev/null || true
  for n in gw far wl; do sudo systemctl stop frr@$n 2>/dev/null || true; frr_stop $n; done
  # give the control VF back (its VLAN sub-devices would follow it into the root namespace: delete them first)
  if ip netns list | grep -q "^gw"; then for d in $(ns gw ls /sys/class/net | grep "^ctl\." || true); do ns gw ip link del $d; done; ns gw ip link set ctl netns 1 name $VFNAME 2>/dev/null || true; fi
  for d in $(ip -o link show type vlan 2>/dev/null | awk -F': ' '{print $2}' | cut -d@ -f1 | grep "^ctl\." || true); do sudo ip link del $d; done
  sudo pkill -x iperf3 2>/dev/null || true                      # a left-over server keeps its (deleted) namespace and its VLAN device alive
  for n in wl wl2 gw fh; do ip netns list | grep -q "^$n" && { sudo ip netns pids $n | xargs -r sudo kill 2>/dev/null; sudo ip netns del $n 2>/dev/null; } || true; done
  for v in v100 v200 ctl; do sudo ip link del $v 2>/dev/null || true; done
  if ip netns list | grep -q "^$FAR"; then
    for v in gretap1 gretap6 vx100 vx20001 fh0 brf100 brf20001 lo5 vrfF f100 f200; do ns $FAR ip link del $v 2>/dev/null || true; done
    ns $FAR ip xfrm state flush 2>/dev/null || true; ns $FAR ip xfrm policy flush 2>/dev/null || true
    ns $FAR ip addr flush dev $CX3 2>/dev/null || true
  else
    sudo ip netns add $FAR; sudo ip link set $CX3 netns $FAR
  fi
  sudo ip addr flush dev $NIC; sudo ip link set $NIC mtu 1600; sudo ip link set $NIC up
  sudo $B --fwd 0 --punt 0 >/dev/null; sudo $B --side n --pause 0 >/dev/null 2>&1 || true
}
# FRR instances: `ip netns exec` gives the process tree a private mount namespace, so each instance gets its own
# directories bind-mounted over /etc/frr and /run/frr (the daemons keep their standard paths; no pathspace needed).
FRRNS=/var/lib/frrns
frrns() { local n=$1; shift; sudo ip netns exec $n sh -c "mount --bind $FRRNS/$n/run /run/frr && mount --bind $FRRNS/$n/etc /etc/frr && exec \"\$@\"" -- "$@"; }
vty() { local n=$1; shift; frrns $n vtysh "$@"; }
frr_stop() { local n=$1; [ -d $FRRNS/$n/run ] && ip netns list | grep -q "^$n" && frrns $n /usr/lib/frr/frrinit.sh stop >/dev/null 2>&1 || true
  ip netns list | grep -q "^$n" && sudo ip netns pids $n | xargs -r sudo kill 2>/dev/null || true; }
frr_instance() {  # name, config on stdin
  local n=$1
  sudo tee /tmp/frr_$n.conf >/dev/null
  sudo bash -c "mkdir -p $FRRNS/$n/run $FRRNS/$n/etc && sed -e 's/^bgpd=no/bgpd=yes/' /etc/frr/daemons > $FRRNS/$n/etc/daemons &&
    mv /tmp/frr_$n.conf $FRRNS/$n/etc/frr.conf && echo 'service integrated-vtysh-config' > $FRRNS/$n/etc/vtysh.conf &&
    chown -R frr:frr $FRRNS/$n && chmod 750 $FRRNS/$n/run $FRRNS/$n/etc && chmod 640 $FRRNS/$n/etc/*"
  frrns $n /usr/lib/frr/frrinit.sh start >/dev/null 2>&1 </dev/null
}
setup() {
  clean
  # ---- far: remote leaf (software VXLAN) with host fh behind it
  ns $FAR ip link set lo up; ns $FAR ip link set $CX3 mtu 1600 up; ns $FAR ip addr add 192.168.90.2/24 dev $CX3
  ns $FAR ip link add vrfF type vrf table 1001; ns $FAR ip link set vrfF up
  ns $FAR ip link add brf100 type bridge; ns $FAR ip link set brf100 address $GWMAC mtu 1500 master vrfF up; ns $FAR ip addr add 192.168.81.1/24 dev brf100
  ns $FAR ip addr add 2001:db8:81::1/64 dev brf100
  ns $FAR ip link add vx100 type vxlan id 10100 local 192.168.90.2 dstport 4789 nolearning
  ns $FAR ip link set vx100 mtu 1500 master brf100 up; ns $FAR bridge link set dev vx100 learning off
  sudo ip netns add fh; ns $FAR ip link add fh0 type veth peer name fh1 netns fh
  ns $FAR ip link set fh0 master brf100 up
  ns fh ip link set lo up; ns fh ip link set fh1 address $FHMAC up; ns fh ip addr add 192.168.81.2/24 dev fh1; ns fh ip route add default via 192.168.81.1
  ns fh ip addr add 2001:db8:81::2/64 dev fh1; ns fh ip -6 route add default via 2001:db8:81::1
  ns $FAR ip link add brf20001 type bridge; ns $FAR ip link set brf20001 master vrfF up
  ns $FAR ip link add vx20001 type vxlan id 20001 local 192.168.90.2 dstport 4789 nolearning; ns $FAR ip link set vx20001 master brf20001 up
  ns $FAR ip link add lo5 type dummy; ns $FAR ip link set lo5 master vrfF up; ns $FAR ip addr add 10.5.5.5/8 dev lo5; ns $FAR ip addr add 2001:db8:5::5/48 dev lo5
  # mirror collector: GRE (transparent Ethernet bridging) terminated at 10.5.5.5 in vrfF, any sender; the mirrored frames count on it
  ns $FAR ip link add gretap1 type gretap local 10.5.5.5; ns $FAR ip link set gretap1 up     # unbound: the GRE lookup must match packets entering via the L3VNI bridge in vrfF
  ns $FAR ip link add gretap6 type ip6gretap local 2001:db8:5::5; ns $FAR ip link set gretap6 up   # IPv6 GRE carrier collector
  # mirror policy for evpnd: TCP from the workloads in VNI 10100 to port 5201 -> GRE to 10.5.5.5 through the L3VNI (vrf1)
  echo '{"sessions": {"1": {"target": "10.5.5.5", "vrf": "vrf1", "gre_src": "10.1.1.1", "sa": 3}, "2": {"target": "2001:db8:5::5", "vrf": "vrf1", "gre_src": "2001:db8:1::1"}},' > /tmp/evpnd-mirror.json
  echo ' "sas": {"3": {"key": "'$ESPKEY3'", "salt": "0x'$ESPSALT3'", "spi": "0x1003"}, "7": {"key": "'$ESPKEY'", "salt": "0x'$ESPSALT'", "spi": "0x1007"}, "9": {"key": "'$ESPKEY2'", "salt": "0x'$ESPSALT2'", "spi": "0x2009"}},' >> /tmp/evpnd-mirror.json
  # the IPv4 mirror session is ESP-protected (SA 3, SPI 0x1003, one direction): far decrypts, the policy covers GRE from the gateway's loopback
  ns $FAR ip xfrm state add src 10.1.1.1 dst 10.5.5.5 proto esp spi 0x1003 mode transport aead "rfc4106(gcm(aes))" 0x$ESPKEY3$ESPSALT3 128 sel src 10.1.1.1 dst 10.5.5.5 proto gre
  ns $FAR ip xfrm policy add src 10.1.1.1 dst 10.5.5.5 proto gre dir in tmpl proto esp mode transport level required
  echo ' "rules": [{"session": 1, "from": "nic", "vni": 10100, "ip": 4, "proto": 6, "dport": 5201},' >> /tmp/evpnd-mirror.json
  echo '           {"session": 2, "from": "nic", "vni": 10100, "ip": 6, "proto": 6, "dport": 5201},' >> /tmp/evpnd-mirror.json
  echo '           {"action": "encrypt", "sa": 7, "from": "nic", "ip": 4, "src": "192.168.82.0/24", "dst": "10.5.5.5/32"}]}' >> /tmp/evpnd-mirror.json
  # ESP peer in far: our SA 7 (SPI 0x1007) protects wl2 -> 10.5.5.5 (card encrypts, far's kernel decrypts); far encrypts the
  # replies with SPI 0x2009 = our decryption SA 9 (index = SPI low bits). rfc4106 key = AES-256 key || salt.
  ns $FAR ip xfrm state add src 192.168.82.20 dst 10.5.5.5 proto esp spi 0x1007 mode transport aead "rfc4106(gcm(aes))" 0x$ESPKEY$ESPSALT 128 sel src 192.168.82.20 dst 10.5.5.5
  ns $FAR ip xfrm state add src 10.5.5.5 dst 192.168.82.20 proto esp spi 0x2009 mode transport aead "rfc4106(gcm(aes))" 0x$ESPKEY2$ESPSALT2 128 sel src 10.5.5.5 dst 192.168.82.20
  ns $FAR ip xfrm policy add src 192.168.82.20 dst 10.5.5.5 dir in tmpl proto esp mode transport level required
  ns $FAR ip xfrm policy add src 10.5.5.5 dst 192.168.82.20 dir out tmpl proto esp mode transport level required
  ns $FAR sysctl -qw net.ipv6.conf.all.forwarding=1 net.ipv4.ip_forward=1 net.ipv4.conf.all.rp_filter=0 net.ipv4.conf.default.rp_filter=0 net.ipv4.tcp_l3mdev_accept=1 net.ipv4.udp_l3mdev_accept=1
  # ---- gw: the leaf's control plane behind the control VLAN
  sudo ip netns add gw
  if [ -e /sys/class/net/$VFNAME ]; then                     # control VF (tools/sriov.sh): the VF itself is ctl (tag popped by the e-switch rules)
    sudo ip link set $NIC vf 0 mac $GWMAC 2>/dev/null || true; sudo ip link set $VFNAME netns gw; ns gw ip link set $VFNAME name ctl
    CTLMTU=1504; echo "control plane on VF $VFNAME"
  else mkvlan $NIC ctl 4000; sudo ip link set ctl netns gw; CTLMTU=1554; fi
  ns gw ip link set lo up; ns gw ip link set ctl address $GWMAC mtu $CTLMTU up; ns gw ip addr add 192.168.90.1/24 dev ctl
  ns gw ip link add vrf1 type vrf table 1001; ns gw ip link set vrf1 up
  ns gw ip link add lo1 type dummy; ns gw ip link set lo1 master vrf1 up; ns gw ip addr add 10.1.1.1/32 dev lo1; ns gw ip addr add 2001:db8:1::1/128 dev lo1   # mirror GRE sources: routable in the collector's VRF (type-5), else rp_filter at the collector drops them
  for v in 100:81 200:82; do vid=${v%:*}; net=${v#*:}
    ns gw ip link add br$vid type bridge; ns gw ip link set br$vid address $GWMAC mtu 1500 master vrf1 up   # default ageing (300 s): the card's activity bitmaps refresh entries in use
    ns gw ip addr add 192.168.$net.1/24 dev br$vid; ns gw ip addr add 2001:db8:$net::1/64 dev br$vid
    ns gw ip link add link ctl name ctl.$vid type vlan id $vid; ns gw ip link set ctl.$vid master br$vid up
    ns gw ip link add vxlan$vid type vxlan id 10$vid local 192.168.90.1 dstport 4789 nolearning
    ns gw ip link set vxlan$vid mtu 1500 master br$vid up; ns gw bridge link set dev vxlan$vid learning off
    # the card replicates workload BUM to the flood list itself (evpnd mirrors the type-3 entries of vxlan$vid) and punts one
    # copy: isolated ports keep the kernel from flooding that copy back into vxlan$vid (SVI-originated BUM still reaches both)
    ns gw bridge link set dev ctl.$vid isolated on; ns gw bridge link set dev vxlan$vid isolated on
  done
  # the L3VNI's SVI needs a MAC of its own (the RMAC in type-2/type-5 routes); FRR drops routes whose RMAC is one of its SVI MACs
  ns gw ip link add br20001 type bridge; ns gw ip link set br20001 address $RTMAC master vrf1 up
  ns gw ip link add vxlan20001 type vxlan id 20001 local 192.168.90.1 dstport 4789 nolearning; ns gw ip link set vxlan20001 master br20001 up
  ns gw sysctl -qw net.ipv6.conf.all.forwarding=1 net.ipv4.ip_forward=1 net.ipv4.conf.all.rp_filter=0 net.ipv4.conf.default.rp_filter=0
  # ---- workloads
  for w in wl:100:81:10:$WL1MAC wl2:200:82:20:$WL2MAC; do
    IFS=: read -r n vid net host mac <<<"$w"
    sudo ip netns add $n; mkvlan $NIC v$vid $vid; sudo ip link set v$vid netns $n
    ns $n ip link set lo up; ns $n ip link set v$vid address $mac mtu 1500 up; ns $n ip addr add 192.168.$net.$host/24 dev v$vid; ns $n ip route add default via 192.168.$net.1
    ns $n ip addr add 2001:db8:$net::$host/64 dev v$vid; ns $n ip -6 route add default via 2001:db8:$net::1
  done
  ns wl ip link add d0 type dummy; ns wl ip link set d0 up; ns wl ip addr add 10.77.0.1/24 dev d0; ns wl ip addr add 2001:db8:77::1/64 dev d0
  # ---- FRR
  frr_instance gw <<CFG
frr defaults datacenter
hostname gw
log syslog informational
!
vrf vrf1
 vni 20001
exit-vrf
!
router bgp 65001
 bgp router-id 192.168.90.1
 no bgp ebgp-requires-policy
 no bgp default ipv4-unicast
 neighbor 192.168.90.2 remote-as 65002
 !
 address-family l2vpn evpn
  neighbor 192.168.90.2 activate
  advertise-all-vni
 exit-address-family
exit
!
router bgp 65001 vrf vrf1
 bgp router-id 192.168.90.1
 no bgp ebgp-requires-policy
 no bgp default ipv4-unicast
 neighbor 192.168.81.10 remote-as 65010
 neighbor 2001:db8:81::10 remote-as 65010
 !
 address-family ipv4 unicast
  neighbor 192.168.81.10 activate
  redistribute connected
 exit-address-family
 !
 address-family ipv6 unicast
  neighbor 2001:db8:81::10 activate
  redistribute connected
 exit-address-family
 !
 address-family l2vpn evpn
  advertise ipv4 unicast
  advertise ipv6 unicast
 exit-address-family
exit
CFG
  frr_instance far <<CFG
frr defaults datacenter
hostname far
log syslog informational
!
vrf vrfF
 vni 20001
exit-vrf
!
router bgp 65002
 bgp router-id 192.168.90.2
 no bgp ebgp-requires-policy
 no bgp default ipv4-unicast
 neighbor 192.168.90.1 remote-as 65001
 !
 address-family l2vpn evpn
  neighbor 192.168.90.1 activate
  advertise-all-vni
 exit-address-family
exit
!
router bgp 65002 vrf vrfF
 bgp router-id 192.168.90.2
 no bgp ebgp-requires-policy
 !
 address-family ipv4 unicast
  redistribute connected
 exit-address-family
 !
 address-family ipv6 unicast
  redistribute connected
 exit-address-family
 !
 address-family l2vpn evpn
  advertise ipv4 unicast
  advertise ipv6 unicast
 exit-address-family
exit
CFG
  frr_instance wl <<CFG
frr defaults datacenter
hostname wl
log syslog informational
!
! the gateway exports EVPN host routes (/32, /128) of the workload's own subnet; a host must not route to its neighbours
! through the anycast gateway (the far leaf's bridge drops frames carrying its own anycast MAC as source), so drop them
ip prefix-list NOHOST seq 5 deny 192.168.81.0/24 ge 25
ip prefix-list NOHOST seq 10 permit any
ipv6 prefix-list NOHOST6 seq 5 deny 2001:db8:81::/64 ge 65
ipv6 prefix-list NOHOST6 seq 10 permit any
route-map FROMGW permit 10
 match ip address prefix-list NOHOST
exit
route-map FROMGW6 permit 10
 match ipv6 address prefix-list NOHOST6
exit
router bgp 65010
 bgp router-id 10.77.0.1
 no bgp ebgp-requires-policy
 no bgp default ipv4-unicast
 neighbor 192.168.81.1 remote-as 65001
 neighbor 2001:db8:81::1 remote-as 65001
 !
 address-family ipv4 unicast
  neighbor 192.168.81.1 activate
  neighbor 192.168.81.1 route-map FROMGW in
  redistribute connected
 exit-address-family
 !
 address-family ipv6 unicast
  neighbor 2001:db8:81::1 activate
  neighbor 2001:db8:81::1 route-map FROMGW6 in
  redistribute connected
 exit-address-family
exit
CFG
  # ---- the card follows the gw kernel
  sudo $B --side n --clear >/dev/null; sudo $B --side q --clear >/dev/null
  sudo $B --side n --pause 1 >/dev/null     # PAUSE towards the host NIC when the 40G fabric side is oversubscribed (the NIC honours it: ethtool -a rx on)
  sudo rm -f /tmp/evpnd.log
  sudo systemd-run --unit evpnd --collect -p StandardOutput=append:/tmp/evpnd.log -p StandardError=append:/tmp/evpnd.log ${BITW_SYSID:+--setenv=BITW_SYSID=$BITW_SYSID} \
    ip netns exec gw $HERE/evpnd.py -v --ctl-vid 4000 --mirror /tmp/evpnd-mirror.json >/dev/null                 # explicit: on the control VF ctl is not a VLAN sub-device
  sleep 2; cat /tmp/evpnd.log
}
p() { local n=$1 dst=$2 what=$3; if ns $n ping -c 4 -i 0.2 -W 1 $dst >/dev/null 2>&1; then echo "OK    $what ($n -> $dst)"; else echo "FAIL  $what ($n -> $dst)"; fi; }
pings() {
  p wl  192.168.81.1  "workload -> anycast gateway SVI (ARP answered by the card, ICMP punt + inject)"
  p wl2 192.168.82.1  "workload 2 -> anycast gateway SVI"
  p gw  192.168.90.2  "gateway underlay -> far (inject to fabric, raw punt back)"
  p wl  192.168.81.2  "L2VNI 10100: workload -> host behind far (ARP replicated by the card to the flood list, type-2 MAC -> act 5)"
  p fh  192.168.81.10 "L2VNI 10100: host behind far -> workload (decap, act 6)"
  p wl  192.168.82.20 "routing between local VLANs on the card (neighbour-derived /32 routes, act 7)"
  p wl2 192.168.81.10 "routing between local VLANs, other direction"
  p wl  10.5.5.5      "type-5 10/8 from far -> route into the L3VNI (act 8)"
  p wl2 10.5.5.5      "same from VLAN 200, return through the L3VNI (act 7 on a decapsulated frame)"
  p fh  192.168.82.20 "far -> workload via the L3VNI (symmetric IRB)"
  p fh  10.77.0.1     "far -> prefix the workload advertised over BGP (type-5 -> L3VNI -> local next hop)"
  p wl2 10.77.0.1     "VLAN 200 -> workload-advertised prefix (BGP route, local next hop)"
  echo "--- IPv6"
  p wl  2001:db8:81::1  "v6: workload -> anycast gateway SVI (NS answered by the card: self route, ICMPv6 via punt)"
  p wl  2001:db8:81::2  "v6: L2VNI stretch workload -> host behind far (ND flooded by the kernel)"
  p wl  2001:db8:82::20 "v6: routing between local VLANs on the card (/128 from ND)"
  p wl2 2001:db8:81::10 "v6: other direction"
  p wl  2001:db8:5::5   "v6: type-5 /48 from far -> into the L3VNI"
  p fh  2001:db8:82::20 "v6: far -> workload via the L3VNI (act 7 on a decapsulated v6 frame)"
  p fh  2001:db8:77::1  "v6: far -> prefix the workload advertised over BGP (v6 session to the SVI)"
  p wl2 2001:db8:77::1  "v6: VLAN 200 -> workload-advertised prefix"
  echo "--- responder"
  local r g g6
  r=$(sudo $B --side n | sed -n 's/.*answered \([0-9]*\).*/\1/p' | head -1)
  if [ "${r:-0}" -gt 0 ]; then echo "OK    ARP/ND requests for the anycast gateway answered by the card ($r)"; else echo "FAIL  no ARP/ND request answered by the card"; fi
  g=$(ns wl ip neigh show 192.168.81.1 | awk '{print $5}'); g6=$(ns wl ip -6 neigh show 2001:db8:81::1 | awk '{print $5}')
  [ "$g" = "$GWMAC" ] && echo "OK    workload resolved the gateway IPv4 ($g)" || echo "FAIL  gateway IPv4 neighbour in wl: '$g'"
  [ "$g6" = "$GWMAC" ] && echo "OK    workload resolved the gateway IPv6 ($g6)" || echo "FAIL  gateway IPv6 neighbour in wl: '$g6'"
}
iperf() {
  for t in "wl 192.168.81.2 fh L2VNI" "wl 192.168.82.20 wl2 routed-hairpin" "wl2 10.5.5.5 far L3VNI" "fh 192.168.82.20 wl2 L3VNI-inbound" "fh 10.77.0.1 wl BGP-prefix-inbound" "wl 2001:db8:82::20 wl2 v6-routed-hairpin" "wl2 2001:db8:5::5 far v6-L3VNI"; do
    set -- $t; (ns $3 iperf3 -s -1 >/dev/null 2>&1 &); sleep 1
    echo "--- TCP $4: $1 -> $2"; ns $1 iperf3 -c $2 -t 4 2>&1 | grep -E "receiver" || echo "iperf failed"
  done
  echo "--- ESP (wl2 -> 10.5.5.5 encrypted by the card, far decrypts and replies encrypted, the card decrypts)"
  local e0 e1 d0 d1
  e0=$(sudo $B --side q | sed -n 's/.*encrypted \([0-9]*\).*/\1/p' | head -1); d0=$(sudo $B --side q | sed -n 's/.*decrypted \([0-9]*\).*/\1/p' | head -1)
  if ns wl2 ping -c 4 -i 0.2 -W 1 10.5.5.5 >/dev/null 2>&1; then echo "OK    wl2 -> 10.5.5.5 through ESP"; else echo "FAIL  wl2 -> 10.5.5.5 through ESP"; fi
  e1=$(sudo $B --side q | sed -n 's/.*encrypted \([0-9]*\).*/\1/p' | head -1); d1=$(sudo $B --side q | sed -n 's/.*decrypted \([0-9]*\).*/\1/p' | head -1)
  echo "      card: encrypted +$((e1 - e0)) decrypted +$((d1 - d0)); far xfrm:"; ns $FAR ip -s xfrm state | grep -E "spi|lifetime current|replay-window" | head -8 | sed 's/^/      /'
  # 100k replies through the decryption engine: no loss and no bad ICV (a 1e-4 loss would be invisible to the pings above)
  b0=$(sudo $B --side q | sed -n 's/.*bad ICV \([0-9]*\).*/\1/p' | head -1)
  fl=$(ns wl2 ping -q -f -c 100000 -s 64 10.5.5.5 2>/dev/null | awk '/transmitted/{print $4}')
  b1=$(sudo $B --side q | sed -n 's/.*bad ICV \([0-9]*\).*/\1/p' | head -1)
  if [ "${fl:-0}" = 100000 ] && [ "$((b1 - b0))" = 0 ]; then echo "OK    ESP flood: 100000 replies received, bad ICV +0"; else echo "FAIL  ESP flood: ${fl:-?}/100000 replies, bad ICV +$((b1 - b0))"; fi
  (ns $FAR iperf3 -s -1 >/dev/null 2>&1 &); sleep 1; echo "--- TCP ESP: wl2 -> 10.5.5.5"; ns wl2 iperf3 -c 10.5.5.5 -t 4 2>&1 | grep -E "receiver" || echo "iperf failed"
  echo "--- mirror"
  local mc mr
  mc=$(ns $FAR ip -s link show gretap1 | awk '/RX:/{getline; print $2}'); mr=$(sudo $B --side n | sed -n 's/.*mirrored \([0-9]*\).*/\1/p' | head -1)
  if [ "${mc:-0}" -gt 0 ]; then echo "OK    mirror (ESP-protected GRE, far decrypts): $mc frames at the collector behind far ($mr frames mirrored by the card)"; else echo "FAIL  mirror: nothing at the collector (card mirrored ${mr:-?})"; fi
  mc=$(ns $FAR ip -s link show gretap6 | awk '/RX:/{getline; print $2}')
  if [ "${mc:-0}" -gt 0 ]; then echo "OK    mirror over an IPv6 GRE carrier: $mc frames at the IPv6 collector"; else echo "FAIL  mirror over IPv6 GRE: nothing at the IPv6 collector"; fi
}
bgp() {
  vty gw -c "show bgp l2vpn evpn summary" -c "show bgp vrf vrf1 ipv4 unicast summary" -c "show bgp vrf vrf1 ipv6 unicast summary" -c "show evpn vni" -c "show evpn mac vni all" -c "show evpn arp-cache vni all" -c "show ip route vrf vrf1" -c "show ipv6 route vrf vrf1"
  echo "--- far"; vty far -c "show bgp l2vpn evpn summary" -c "show ip route vrf vrfF"
  echo "--- wl"; vty wl -c "show bgp ipv4 unicast summary"
}
case "${1:-}" in
  setup) setup ;;
  ping) pings ;;
  iperf) iperf ;;
  bgp) bgp ;;
  log) cat /tmp/evpnd.log ;;
  status) sudo $B | grep -E "^side|^gateway|fwd:|editor|rx_mac|fifo \(" | cut -c1-170; sudo $B --tables ;;
  clean) clean ;;
  all) setup; sleep 20; pings; iperf; sudo $B | grep -E "^side|^gateway|fwd:|editor|rx_mac|fifo \(" | cut -c1-170 ;;
  *) echo "usage: $0 setup|ping|iperf|status|bgp|log|clean|all" ;;
esac
