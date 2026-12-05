#!/usr/bin/env bash
# VLAN tests through the card with the bitw (VLAN) bitstream: host side = VLAN subinterfaces on the ConnectX-4 Lx,
# far side = the ConnectX-3 in the "far" namespace (see bitw_test.sh setup). Usage: tools/vlan_test.sh <case>
#   tagged     host v100 <-> far v100, table pass (both tables cleared)
#   drop       same, table N: vid 100 drop  -> ping must fail; far->host still works
#   swap       host v100 <-> far v200: N swaps 100->200, Q swaps 200->100
#   popush     host v100 <-> far untagged: N pops 100, Q pushes 100 on untagged
#   untagdrop  host untagged <-> far untagged with N: vid 0 drop
#   punt       gateway in a namespace "gw" behind the control VLAN 4000 on the NIC (stand-in for the FRR container on a
#              control VF): workload v100 (root ns) pings the gateway 192.168.81.1 (punt + inject hairpin); the far side
#              (untagged = underlay) pings the gateway's underlay address 192.168.90.1 (punt from Q, inject to Q)
set -euo pipefail
cd "$(dirname "$0")"
NIC=${NIC:-enp1s0np0}; NS=far
detect_cx3() { local d n drv; for d in /sys/class/net/*; do n=${d##*/}; case $n in *d1) continue;; esac; drv=$(readlink -f "$d/device/driver" 2>/dev/null || true); [ "${drv##*/}" = mlx4_core ] && { echo "$n"; return 0; }; done; return 0; }
CX3=${CX3:-$(detect_cx3)}
# the port may already live in the namespace from an earlier setup
[ -n "$CX3" ] || CX3=$(sudo ip netns exec $NS sh -c 'for d in /sys/class/net/*; do n=${d##*/}; case $n in *d1) continue;; esac; drv=$(readlink -f "$d/device/driver" 2>/dev/null || true); [ "${drv##*/}" = mlx4_core ] && { echo "$n"; break; }; done' 2>/dev/null || true)
[ -n "$CX3" ] || { echo "no ConnectX-3 port found (set CX3=...)" >&2; exit 1; }
B=./bitw.py
clean() {
  for v in 100 200; do sudo ip link del v$v 2>/dev/null || true; sudo ip netns exec $NS ip link del f$v 2>/dev/null || true; done
  sudo ip addr flush dev $NIC; sudo ip netns exec $NS ip addr flush dev $CX3
  sudo $B --side n --table-clear >/dev/null; sudo $B --side q --table-clear >/dev/null
}
hostvlan() { sudo ip link add link $NIC name v$1 type vlan id $1; sudo ip link set v$1 up; sudo ip addr add 192.168.$2.1/24 dev v$1; }
farvlan()  { sudo ip netns exec $NS ip link add link $CX3 name f$1 type vlan id $1; sudo ip netns exec $NS ip link set f$1 up; sudo ip netns exec $NS ip addr add 192.168.$2.2/24 dev f$1; }
pingit() { ping -c 4 -i 0.2 -W 1 192.168.$1.2 >/dev/null 2>&1 && echo "ping 192.168.$1.2: OK" || echo "ping 192.168.$1.2: FAIL"; }
farping() { sudo ip netns exec $NS ping -c 4 -i 0.2 -W 1 192.168.$1.1 >/dev/null 2>&1 && echo "far ping 192.168.$1.1: OK" || echo "far ping 192.168.$1.1: FAIL"; }
case "$1" in
  tagged)    clean; hostvlan 100 81; farvlan 100 81; sleep 1; pingit 81 ;;
  drop)      clean; hostvlan 100 81; farvlan 100 81; sleep 1; pingit 81; sudo $B --side n --set 100 drop; pingit 81; sudo $B --side n --set 100 pass; pingit 81 ;;
  swap)      clean; hostvlan 100 81; farvlan 200 81; sleep 1; pingit 81; sudo $B --side n --set 100 swap 200 3; sudo $B --side q --set 200 swap 100 0; pingit 81 ;;
  popush)    clean; hostvlan 100 81; sudo ip netns exec $NS ip addr add 192.168.81.2/24 dev $CX3; sleep 1; pingit 81; sudo $B --side n --set 100 pop; sudo $B --side q --set 0 push 100 0; pingit 81 ;;
  untagdrop) clean; sudo ip addr add 192.168.81.1/24 dev $NIC; sudo ip netns exec $NS ip addr add 192.168.81.2/24 dev $CX3; sleep 1; pingit 81; sudo $B --side n --set 0 drop; pingit 81; farping 81 ;;
  punt)
    clean
    sudo ip netns del gw 2>/dev/null || true
    sudo ip netns add gw
    sudo ip link set $NIC mtu 1504                                                      # room for the second tag (QinQ)
    sudo ip link add link $NIC name ctl type vlan id 4000; sudo ip link set ctl netns gw
    sudo ip netns exec gw ip link set ctl mtu 1500
    sudo ip netns exec gw ip link set ctl address 02:ca:7a:00:00:10
    sudo ip netns exec gw ip link set lo up; sudo ip netns exec gw ip link set ctl up
    sudo ip netns exec gw ip addr add 192.168.90.1/24 dev ctl                          # underlay side of the gateway
    sudo ip netns exec gw ip link add link ctl name ctl.100 type vlan id 100
    sudo ip netns exec gw ip link set ctl.100 up; sudo ip netns exec gw ip addr add 192.168.81.1/24 dev ctl.100   # gateway of VLAN 100
    hostvlan 100 81; sudo ip addr del 192.168.81.1/24 dev v100; sudo ip addr add 192.168.81.10/24 dev v100; sudo ip link set v100 mtu 1500   # workload
    sudo ip netns exec $NS ip addr add 192.168.90.2/24 dev $CX3                           # far side = underlay neighbour
    sudo $B --gw-mac 02:ca:7a:00:00:10 --ctl 4000 0 --punt 1 >/dev/null; sleep 1
    echo "--- workload (v100) -> gateway 192.168.81.1 via punt/inject hairpin"; ping -c 4 -i 0.2 -W 1 -I v100 192.168.81.1 >/dev/null 2>&1 && echo "ping 192.168.81.1 from v100: OK" || echo "ping 192.168.81.1 from v100: FAIL"; ip neigh show dev v100
    echo "--- far (underlay) -> gateway 192.168.90.1 via punt from Q, inject to Q"; farping 90
    echo "--- gateway namespace view"; sudo ip netns exec gw ip -br addr | grep -E "ctl"; sudo ip netns exec gw ip neigh
    echo "--- TCP workload -> gateway through the hairpin"; (sudo ip netns exec gw iperf3 -s -1 >/dev/null 2>&1 &); sleep 1; iperf3 -c 192.168.81.1 -B 192.168.81.10 -t 3 2>&1 | grep -E "receiver"
    echo "--- TCP far (underlay) -> gateway"; (sudo ip netns exec gw iperf3 -s -1 >/dev/null 2>&1 &); sleep 1; sudo ip netns exec $NS iperf3 -c 192.168.90.1 -t 3 2>&1 | grep -E "receiver"
    sudo $B --punt 0 >/dev/null ;;
  clean)     clean; sudo ip netns del gw 2>/dev/null || true; sudo ip link set $NIC mtu 1500 ;;
  *) echo "usage: $0 tagged|drop|swap|popush|untagdrop|punt|clean" ;;
esac
sudo $B 2>/dev/null | grep -E "^side|vlan table|classify|^gateway" | cut -c1-140
