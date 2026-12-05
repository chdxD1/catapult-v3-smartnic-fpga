#!/usr/bin/env bash
# VLAN tests through the card with the bitw (VLAN) bitstream: host side = VLAN subinterfaces on the ConnectX-4 Lx,
# far side = the ConnectX-3 in the "far" namespace (see bitw_test.sh setup). Usage: tools/vlan_test.sh <case>
#   tagged     host v100 <-> far v100, table pass (both tables cleared)
#   drop       same, table N: vid 100 drop  -> ping must fail; far->host still works
#   swap       host v100 <-> far v200: N swaps 100->200, Q swaps 200->100
#   popush     host v100 <-> far untagged: N pops 100, Q pushes 100 on untagged
#   untagdrop  host untagged <-> far untagged with N: vid 0 drop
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
  clean)     clean ;;
  *) echo "usage: $0 tagged|drop|swap|popush|untagdrop|clean" ;;
esac
sudo $B 2>/dev/null | grep -E "^side|vlan table" | cut -c1-120
