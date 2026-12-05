#!/usr/bin/env bash
# With the bitw bitstream loaded: put the ConnectX-3 port into a network namespace so that traffic between
# the host (ConnectX-4 Lx, enp1s0np0) and the CX-3 (enp5s0) really crosses the card: host -> CX-4 Lx -> FPGA -> QSFP -> CX-3.
# Usage: tools/bitw_test.sh setup | ping | iperf | status | teardown
set -euo pipefail
NIC=${NIC:-enp1s0np0}; NS=far
# the CX-3 port name follows its PCI slot (enp5s0 in PCIEX1_3, enp4s0 in PCIEX16_2): take the first mlx4_en interface
# (the first port only: the second port of the dual-port card is named *d1 and has no cable)
detect_cx3() { local d n drv; for d in /sys/class/net/*; do n=${d##*/}; case $n in *d1) continue;; esac; drv=$(readlink -f "$d/device/driver" 2>/dev/null || true); [ "${drv##*/}" = mlx4_core ] && { echo "$n"; return 0; }; done; return 0; }
CX3=${CX3:-$(detect_cx3)}
# the port may already live in the namespace from an earlier setup
[ -n "$CX3" ] || CX3=$(sudo ip netns exec $NS sh -c 'for d in /sys/class/net/*; do n=${d##*/}; case $n in *d1) continue;; esac; drv=$(readlink -f "$d/device/driver" 2>/dev/null || true); [ "${drv##*/}" = mlx4_core ] && { echo "$n"; break; }; done' 2>/dev/null || true)
[ -n "$CX3" ] || { echo "no ConnectX-3 port found (set CX3=...)" >&2; exit 1; }
case "${1:-status}" in
  setup)
    sudo ip netns exec $NS ip link set $CX3 netns 1 2>/dev/null || true   # bring it back if a previous setup moved it
    sudo ip netns del $NS 2>/dev/null || true
    sudo ip addr flush dev $NIC; sudo ip addr flush dev $CX3 2>/dev/null || true
    sudo ip netns add $NS
    sudo ip link set $CX3 netns $NS
    sudo ip netns exec $NS ip link set lo up
    sudo ip netns exec $NS ip link set $CX3 up
    sudo ip netns exec $NS ethtool -s $CX3 autoneg off speed 40000 duplex full 2>/dev/null || true
    sudo ip netns exec $NS ip addr add 192.168.79.2/24 dev $CX3
    sudo ip link set $NIC up; sudo ip addr add 192.168.79.1/24 dev $NIC
    sleep 2; ip -br addr show $NIC; sudo ip netns exec $NS ip -br addr show $CX3 ;;
  ping)   ping -c ${2:-5} -i 0.2 192.168.79.2 ;;
  iperf)  (sudo ip netns exec $NS iperf3 -s -1 -D >/dev/null 2>&1 || sudo ip netns exec $NS iperf3 -s -1 >/dev/null 2>&1 &) ; sleep 1; iperf3 -c 192.168.79.2 -t ${2:-5} ${3:-} ;;
  status) ip -s link show $NIC | sed -n 3,6p; sudo ip netns exec $NS ip -s link show $CX3 | sed -n 3,6p; ethtool -S $NIC | grep -E "^\s+(rx|tx)_(packets|bytes)_phy|rx_crc_errors_phy|rx_out_of_buffer"; sudo ip netns exec $NS ethtool -S $CX3 | grep -E "^\s+(rx|tx)_packets:|rx_crc_errors|rx_length_errors|rx_errors" ;;
  teardown) sudo ip netns del $NS 2>/dev/null || true; sudo ip addr flush dev $NIC; sleep 1; ip -br link show $CX3 ;;
  *) echo "usage: $0 setup|ping [n]|iperf [sec] [opts]|status|teardown" ;;
esac
