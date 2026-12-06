#!/usr/bin/env bash
# Control VF for the EVPN control plane: one SR-IOV VF of the ConnectX-4 Lx carries the control VLAN (4000) so that the
# gateway namespace (FRR + evpnd) sits on its own PCI function instead of a VLAN sub-device of the PF.
# The e-switch runs in switchdev mode with two flower rules, so that it never switches between the PF and the VF locally
# (the FPGA is the switch): uplink ingress, VLAN 4000 -> pop the tag -> VF representor; VF representor ingress, everything
# -> push tag 4000 -> uplink. The VF is thus an untagged control port (underlay address on it, workload SVIs as VLAN
# sub-devices); the control tag only exists on the FPGA link. Everything else from the wire still lands on the PF.
# Found on the way: the VF's receive steering drops frames that carry two 802.1Q tags (rx_steer_missed_packets), so the
# tag has to come off before the VF; and this firmware (14.30) offloads neither rule, they run in the kernel (fine for
# control-plane traffic). The VF MAC is set from the PF side (the untrusted VF may not change it itself).
#   tools/sriov.sh fw        show the SR-IOV firmware settings (mstconfig); `fw set` enables SR-IOV with NUM_OF_VFS=4
#                            (the stock 200 MiB VF BAR window failed to assign without Above-4G decoding), needs a reboot
#   tools/sriov.sh setup     create the VF, switchdev mode, steering rules; the VF stays in the root namespace as $VFNAME
#   tools/sriov.sh status    VF, representor, offloaded rules, counters
#   tools/sriov.sh clean     rules off, legacy mode, VF removed
# evpn_frr.sh picks the VF up automatically when $VFNAME exists (the VF becomes `ctl` inside gw).
set -euo pipefail
NIC=${NIC:-enp1s0np0}; VFNAME=${VFNAME:-ctlvf}; CTLVID=${CTLVID:-4000}; NVF=${NVF:-1}
PCI=$(basename "$(readlink -f /sys/class/net/$NIC/device)")
dl=pci/$PCI
fw() {
  sudo mstconfig -d $PCI q 2>/dev/null | grep -E "SRIOV_EN|NUM_OF_VFS|VF_LOG_BAR_SIZE|LOG_BAR_SIZE|NUM_OF_PF" || { echo "mstconfig failed (mstflint installed?)" >&2; exit 1; }
  if [ "${1:-}" = set ]; then sudo mstconfig -y -d $PCI set SRIOV_EN=1 NUM_OF_VFS=4 && echo "reboot (power cycle) for the new VF BAR window"; fi
}
rep_of() {  # representor netdev of VF n
  for d in /sys/class/net/*; do n=${d##*/}; [ -f $d/phys_port_name ] || continue
    [ "$(cat $d/phys_port_name 2>/dev/null)" = "pf0vf$1" ] && [ "$(cat $d/phys_switch_id 2>/dev/null)" = "$(cat /sys/class/net/$NIC/phys_switch_id 2>/dev/null)" ] && { echo $n; return; }
  done
}
vf_of() { basename "$(readlink -f /sys/class/net/$NIC/device/virtfn$1/net/* 2>/dev/null | head -1)" 2>/dev/null || true; }
setup() {
  [ -f /sys/class/net/$NIC/device/sriov_totalvfs ] || { echo "$NIC has no SR-IOV capability (firmware: tools/sriov.sh fw set, then reboot; BIOS: Above-4G decoding)" >&2; exit 1; }
  echo "total VFs supported: $(cat /sys/class/net/$NIC/device/sriov_totalvfs)"
  clean >/dev/null 2>&1 || true
  echo $NVF | sudo tee /sys/class/net/$NIC/device/sriov_numvfs >/dev/null; sleep 1
  # switchdev needs the VFs unbound from their driver while the mode changes
  for v in $(seq 0 $((NVF - 1))); do p=$(basename "$(readlink -f /sys/class/net/$NIC/device/virtfn$v)"); echo $p | sudo tee /sys/bus/pci/drivers/mlx5_core/unbind >/dev/null 2>&1 || true; done
  sudo devlink dev eswitch set $dl mode switchdev
  for v in $(seq 0 $((NVF - 1))); do p=$(basename "$(readlink -f /sys/class/net/$NIC/device/virtfn$v)"); echo $p | sudo tee /sys/bus/pci/drivers/mlx5_core/bind >/dev/null; done
  sleep 2
  VF=$(vf_of 0); REP=$(rep_of 0)
  [ -n "$VF" ] && [ -n "$REP" ] || { echo "VF ($VF) or representor ($REP) not found"; ip -br link; exit 1; }
  sudo ip link set $VF down; sudo ip link set $NIC vf 0 mac ${GWMAC:-02:ca:7a:00:00:10} 2>/dev/null || true
  sudo ip link set $VF name $VFNAME; sudo ip link set $VFNAME mtu 1504 up
  sudo ip link set $REP mtu 1554 up; sudo ip link set $NIC mtu 1600 up
  # steering: VLAN $CTLVID from the wire -> tag popped -> VF; everything the VF sends -> tag pushed -> wire (no local switching)
  sudo tc qdisc add dev $NIC ingress 2>/dev/null || true; sudo tc qdisc add dev $REP ingress 2>/dev/null || true
  sudo tc filter add dev $NIC ingress protocol 802.1Q pref 10 flower vlan_id $CTLVID action vlan pop action mirred egress redirect dev $REP
  sudo tc filter add dev $REP ingress protocol all pref 10 flower action vlan push id $CTLVID action mirred egress redirect dev $NIC
  status
}
status() {
  echo "e-switch: $(sudo devlink dev eswitch show $dl 2>/dev/null)"
  echo "VFs: $(cat /sys/class/net/$NIC/device/sriov_numvfs 2>/dev/null) ($(cat /sys/class/net/$NIC/device/sriov_totalvfs 2>/dev/null) possible)"
  ip -br link show | grep -E "^($NIC|$VFNAME|.*vf0|$(rep_of 0 || echo none))" || true
  for d in $NIC $(rep_of 0); do [ -n "$d" ] && { echo "--- $d ingress"; sudo tc -s filter show dev $d ingress 2>/dev/null | grep -E "flower|vlan_id|in_hw|not_in_hw|redirect|Sent" || true; }; done
  for n in gw; do ip netns list | grep -q "^$n" && { echo "--- in netns $n:"; sudo ip netns exec $n ip -br link show | grep -E "$VFNAME|ctl" || true; }; done
}
clean() {
  for n in gw; do ip netns list | grep -q "^$n" && { for d in $(sudo ip netns exec $n ls /sys/class/net | grep "^ctl\." || true); do sudo ip netns exec $n ip link del $d; done
    sudo ip netns exec $n ip link set $VFNAME netns 1 2>/dev/null || sudo ip netns exec $n ip link set ctl netns 1 name $VFNAME 2>/dev/null || true; }; done
  for d in $(ip -o link show type vlan 2>/dev/null | awk -F': ' '{print $2}' | cut -d@ -f1 | grep "^ctl\." || true); do sudo ip link del $d; done
  REP=$(rep_of 0 || true)
  sudo tc qdisc del dev $NIC ingress 2>/dev/null || true
  [ -n "$REP" ] && sudo tc qdisc del dev $REP ingress 2>/dev/null || true
  [ -e /sys/class/net/$VFNAME ] && sudo ip link set $VFNAME down 2>/dev/null || true
  if [ -f /sys/class/net/$NIC/device/sriov_numvfs ] && [ "$(cat /sys/class/net/$NIC/device/sriov_numvfs)" != 0 ]; then
    for v in $(seq 0 $(($(cat /sys/class/net/$NIC/device/sriov_numvfs) - 1))); do p=$(basename "$(readlink -f /sys/class/net/$NIC/device/virtfn$v)"); echo $p | sudo tee /sys/bus/pci/drivers/mlx5_core/unbind >/dev/null 2>&1 || true; done
    sudo devlink dev eswitch set $dl mode legacy 2>/dev/null || true
    echo 0 | sudo tee /sys/class/net/$NIC/device/sriov_numvfs >/dev/null
  fi
  sudo ip link set $NIC mtu 1600 up
  echo "VF removed, e-switch legacy"
}
case "${1:-}" in
  fw) fw "${2:-}" ;;
  setup) setup ;;
  status) status ;;
  clean) clean ;;
  *) echo "usage: $0 fw [set]|setup|status|clean" ;;
esac
